#include "SimulationManager.h"
#include "CharacterMesh.h"
#include "ColliderRig.h"
#include "DhhCompat.h"
#include "MeshUpdater.h"
#include "PhysicsSolver.h"
#include "REMathBridge.h"
#include "Settings.h"
#include "StrandHairCompat.h"
#include "TressFxMode.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <deque>
#include <format>
#include <limits>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <unordered_set>

namespace DynamicHairPhysics
{
	namespace
	{
		constexpr std::size_t kMaxNPCsPerFrame = 2;
		constexpr double      kMaxNPCFrameBudgetMs = 2.0;
		constexpr std::size_t kMaxNPCQueueSize = 256;
		constexpr double      kNPCMaintenanceIntervalMs = 500.0;
		constexpr double      kNPCDiscoveryIntervalMs = 1500.0;
		// NPC hair simulation: only on-screen NPCs are stepped, within a per-frame time budget.
		constexpr double        kNPCStepBudgetMs = 3.0;
		constexpr std::uint64_t kNPCVisibleWindowFrames = 30;
		// An NPC whose solver missed this many frames (off screen, budget) restarts from rest instead of whipping.
		constexpr std::uint64_t kNPCResetAfterFrames = 20;
		// A tracked NPC whose hair capture is gone (cleared) is re-inspected, at most this often.
		constexpr double kNPCRecaptureRetrySeconds = 2.0;
		// After an NPC head-slot equip change, DHH captures and fits the hair on a queued task: hand it the rest
		// pose and wait before taking the hair back (or re-reading its rest pose once the helmet is off).
		constexpr double kNPCHeadgearHoldSeconds = 0.75;
		// An NPC is let go this far past the distance limit, so one standing at the edge does not switch on and off.
		// With a very short limit the 15% alone would be less than a shift of weight.
		constexpr float kNPCReleaseFactor = 1.15f;
		constexpr float kNPCReleaseMinMargin = 32.0f;
		// NPC idle sway: full strength up close, gone by kNPCIdleZeroDistance (game units from the player).
		constexpr float kNPCIdleFullDistance = 400.0f;
		constexpr float kNPCIdleZeroDistance = 900.0f;
		// Skinning dense hair is the costly part of a frame. When neither the guide pose nor the body under the
		// hair has moved more than this (units, under a millimetre) since the last upload, the upload waits,
		// for at most kMaxSkippedUploads frames in a row: slow idle sway then costs a fraction of a full frame.
		constexpr float         kUploadSkipEpsilon = 0.03f;
		constexpr std::uint32_t kMaxSkippedUploads = 2;
		// Player hair performance line in the log: averaged over this window, written when it is costly.
		constexpr double kPerfWindowSeconds = 10.0;
		constexpr double kPerfLogMinMs = 1.0;
		constexpr double kPerfLogIntervalSeconds = 60.0;
		// Inspection reason for a settings-menu refresh. Without debug logging it writes only the summary and
		// analysis lines, not the full geometry dump.
		constexpr const char* kMenuRefreshReason = "SMF:Refresh";
		// Frame driver fallback. Hair steps right after the game's player update, but a scene mod can stop that
		// update for a whole scene while the actors keep animating and being drawn (OStim NG makes the player
		// AI-driven and switches to its free camera). Once it has not run for this long, the face render hook
		// queues the frame work as a main-thread task, one per frame, until the update comes back. A short stall
		// (a menu closing between the update and the render) is ignored: the fallback steps only from the
		// kFallbackEngageFrames-th task in a row that still finds the update missing.
		constexpr double        kPlayerUpdateStallSeconds = 0.25;
		constexpr std::uint32_t kFallbackEngageFrames = 3;

		struct CompanionEntry
		{
			RE::NiPointer<RE::BSTriShape>                      shape;
			std::shared_ptr<const Analysis::AnalyzedHairAsset> asset;
			const RE::BSTriShape*                              copyOf{ nullptr };  // the mesh it repeats vertex for vertex
			std::size_t                                        mesh{ 0 };          // which of the hair's meshes it is: TressFx::Look::meshes
		};

		// The meshes of one hair. They share the guides, so one solver moves them all.
		struct SimulatedHairGroup
		{
			RE::NiPointer<RE::BSTriShape>                      primaryShape;
			std::shared_ptr<const Analysis::AnalyzedHairAsset> primaryAsset;
			std::size_t                                        primaryMesh{ 0 };  // as CompanionEntry::mesh
			std::vector<CompanionEntry>                        companions;
			Physics::HairPhysicsInstance                       solver;
			TressFx::Hair                                      tressFx;               // moves the hair in that physics mode, and
			bool                                               solverRests{ false };  // the solver has nothing to do then
			bool                                               wasSleeping{ false };
			std::uint64_t                                      lastStepFrame{ 0 };  // NPCs: last frame the solver ran
			// Pose of the last upload (guide segments, torso frame in head space), for the skip check.
			std::vector<Physics::SegmentTransform>             uploadedSegs;
			Math::Vec3                                         uploadedTorsoOrigin{};
			Math::Vec3                                         uploadedTorsoUp{};
			Math::Vec3                                         uploadedTorsoFwd{};
			std::uint32_t                                      skippedUploads{ 0 };
			float                                              poseLever{ 0.0f };  // farthest guide node from the head origin
		};

		struct TrackedActorRecord
		{
			HeadgearInterop::HeadgearPolicy    policy{ HeadgearInterop::HeadgearPolicy::kNormal };
			HairDiscovery::SkeletonBoneCache   bones;
			HairDiscovery::HeadEllipsoid       headEllipsoid;
			HairDiscovery::BodySurfaceProfile  bodySurface;
			std::size_t                        candidateShapeCount{ 0 };
			std::unordered_map<const RE::BSTriShape*, std::shared_ptr<const Analysis::AnalyzedHairAsset>> analyzedShapes;
			std::vector<SimulatedHairGroup>    simGroups;
			bool                               canManageHair{ false };
			float                              npcPendingDt{ 0.0f };  // NPCs: game time since the solver last ran
		};

		// A hairline or a copy: it takes the motion of the strands and does not shape the guides.
		bool FollowsOtherMesh(const Analysis::AnalyzedHairAsset& a_asset)
		{
			return a_asset.regime == Analysis::HairRegime::kCompanionInherited;
		}

		float TorsoChangeSinceUpload(const SimulatedHairGroup& a_grp, const Physics::ColliderSet& a_colliders)
		{
			constexpr float kTorsoLever = 20.0f;
			return !a_colliders.torsoValid ? 0.0f :
			                                 (a_colliders.torsoOrigin - a_grp.uploadedTorsoOrigin).Length() +
			                                     kTorsoLever * ((a_colliders.torsoUp - a_grp.uploadedTorsoUp).Length() +
			                                                       (a_colliders.torsoFwd - a_grp.uploadedTorsoFwd).Length());
		}

		// How far (units) the hair could have moved since the group's last upload: guide segments (rotation
		// taken at the farthest guide node) and the torso frame the collisions and Spine2 skinning follow.
		float PoseChangeSinceUpload(
			SimulatedHairGroup&                           a_grp,
			const std::vector<Physics::SegmentTransform>& a_segs,
			const Physics::ColliderSet&                   a_colliders)
		{
			if (a_grp.uploadedSegs.size() != a_segs.size() || a_segs.empty()) {
				return (std::numeric_limits<float>::max)();
			}
			if (a_grp.poseLever <= 0.0f && a_grp.primaryAsset) {
				float lever = 1.0f;
				for (const auto& chain : a_grp.primaryAsset->chains) {
					for (const auto& node : chain.restNodes) {
						lever = (std::max)(lever, node.Length());
					}
				}
				a_grp.poseLever = lever + 2.0f;
			}
			float change = 0.0f;
			for (std::size_t i = 0; i < a_segs.size(); ++i) {
				const auto& a = a_segs[i];
				const auto& b = a_grp.uploadedSegs[i];
				float rotSq = 0.0f;
				for (int r = 0; r < 3; ++r) {
					for (int c = 0; c < 3; ++c) {
						const float d = a.rot.m[r][c] - b.rot.m[r][c];
						rotSq += d * d;
					}
				}
				change = (std::max)(change, (a.trans - b.trans).Length() + std::sqrt(rotSq) * a_grp.poseLever);
			}
			return (std::max)(change, TorsoChangeSinceUpload(a_grp, a_colliders));
		}

		// Writes every mesh of the hair through a_write(shape, asset, mirrorFrom, mesh). A copy takes the motion just
		// written to the mesh it repeats instead of being skinned again. Returns whether the primary was written.
		template <typename Write>
		bool WriteHairGroup(const SimulatedHairGroup& a_grp, Write&& a_write)
		{
			const bool                         primaryWrote = a_write(a_grp.primaryShape.get(), *a_grp.primaryAsset, nullptr, a_grp.primaryMesh);
			std::vector<const RE::BSTriShape*> written;
			if (primaryWrote) {
				written.push_back(a_grp.primaryShape.get());
			}
			for (const auto& comp : a_grp.companions) {
				const bool sourceWritten = std::ranges::find(written, comp.copyOf) != written.end();
				if (a_write(comp.shape.get(), *comp.asset, sourceWritten ? comp.copyOf : nullptr, comp.mesh)) {
					written.push_back(comp.shape.get());
				}
			}
			return primaryWrote;
		}

		void RememberUpload(
			SimulatedHairGroup&                           a_grp,
			const std::vector<Physics::SegmentTransform>& a_segs,
			const Physics::ColliderSet&                   a_colliders)
		{
			a_grp.uploadedSegs = a_segs;
			a_grp.uploadedTorsoOrigin = a_colliders.torsoOrigin;
			a_grp.uploadedTorsoUp = a_colliders.torsoUp;
			a_grp.uploadedTorsoFwd = a_colliders.torsoFwd;
			a_grp.skippedUploads = 0;
			a_grp.tressFx.Written();
		}

		// The next frame's hair is written whatever it looks like: what is on the mesh is not what was written last.
		void ForgetUpload(SimulatedHairGroup& a_grp)
		{
			a_grp.uploadedSegs.clear();
			a_grp.tressFx.Written(false);
		}

		// Player hair cost, accumulated per frame and written to the log when it is high (see kPerfLogMinMs).
		struct PerfShape
		{
			const void*   shape{ nullptr };
			std::string   name;
			std::uint32_t verts{ 0 };
			std::uint32_t moving{ 0 };
			std::uint32_t rigid{ 0 };
			bool          mirrored{ false };
		};
		struct PerfWindow
		{
			std::chrono::steady_clock::time_point start{};
			std::chrono::steady_clock::time_point lastLog{};
			std::string                           lastShapes;  // hair listed in the last line written
			std::uint32_t                         frames{ 0 };
			std::uint32_t                         uploads{ 0 };
			std::uint32_t                         skipped{ 0 };
			std::uint32_t                         relaxFrames{ 0 };
			double                                totalMs{ 0.0 };
			double                                solverMs{ 0.0 };
			double                                skinMs{ 0.0 };
			double                                activeMs{ 0.0 };
			double                                rigidMs{ 0.0 };
			double                                relaxMs{ 0.0 };
			double                                uploadMs{ 0.0 };
			double                                npcMs{ 0.0 };
			std::vector<PerfShape>                shapes;
		};
		PerfWindow g_perf;  // main thread only

		Analysis::HairAnalysisCache g_analysisCache;

		std::atomic<std::uint64_t> g_frameCounter{ 0 };

		// Frame driver fallback (see kPlayerUpdateStallSeconds).
		std::atomic<std::int64_t>             g_lastPlayerUpdateTicks{ 0 };  // steady_clock ticks; 0 = never ran
		std::atomic<bool>                     g_fallbackFramePending{ false };
		std::uint32_t                         g_fallbackStallStreak = 0;  // main thread only
		bool                                  g_fallbackDriving = false;  // main thread only
		std::uint64_t                         g_fallbackFrames = 0;       // main thread only
		std::chrono::steady_clock::time_point g_fallbackSince{};          // main thread only

		std::atomic<bool>          g_playerRefreshPending{ false };
		std::atomic<bool>          g_playerHasStrands{ false };  // StrandHair draws the player's hair: DHP leaves it alone
		std::atomic<bool>          g_clearAllPending{ false };
		std::atomic<bool>          g_raceSexMenuOpen{ false };

		// Last time the player's hair 3D was rebuilt to re-read a rest pose captured under a DHH fit.
		std::chrono::steady_clock::time_point g_lastUnconfirmedRebuild{};

		std::mutex                                          g_trackerMutex;
		// Never destroyed: when the game ends, what the "AMD TressFX" mode has on the graphics card goes with it.
		auto&                                               g_trackedActors = *new std::unordered_map<RE::FormID, TrackedActorRecord>;

		std::mutex                     g_npcQueueMutex;
		std::deque<RE::FormID>         g_npcPendingQueue;
		std::unordered_set<RE::FormID> g_npcPendingSet;
		// NPCs whose hair is left alone (no inspection, no writes) until the time given; guarded by g_npcQueueMutex.
		std::unordered_map<RE::FormID, std::chrono::steady_clock::time_point> g_npcHoldUntil;

		std::chrono::steady_clock::time_point g_lastNPCMaintenanceTime{};
		std::chrono::steady_clock::time_point g_lastNPCDiscoveryTime{};

		std::size_t g_npcStepCursor = 0;  // round-robin start, so a tight budget never starves the same NPCs

		std::mutex         g_diagMutex;
		DiagnosticSnapshot g_playerDiagSnapshot{};
		LivePhysicsMetrics g_livePhysicsMetrics{};
		std::uint32_t      g_npcTrackedCount = 0;    // guarded by g_diagMutex
		std::uint32_t      g_npcSimulatedCount = 0;  // guarded by g_diagMutex
		double             g_npcSimTimeMs = 0.0;     // guarded by g_diagMutex

		void EnqueueNPCUpdate(RE::FormID a_actorID)
		{
			if (a_actorID == 0 || a_actorID == 0x14) {
				return;
			}
			std::scoped_lock lock(g_npcQueueMutex);
			if (g_npcPendingSet.size() >= kMaxNPCQueueSize || !g_npcPendingSet.insert(a_actorID).second) {
				return;
			}
			g_npcPendingQueue.push_back(a_actorID);
		}

		void ClearNPCQueue()
		{
			std::scoped_lock lock(g_npcQueueMutex);
			g_npcPendingQueue.clear();
			g_npcPendingSet.clear();
			g_npcHoldUntil.clear();
		}

		void HoldNPC(RE::FormID a_actorID, double a_seconds)
		{
			const auto until = std::chrono::steady_clock::now() +
			                   std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(a_seconds));
			std::scoped_lock lock(g_npcQueueMutex);
			auto&            slot = g_npcHoldUntil[a_actorID];
			slot = (std::max)(slot, until);
		}

		bool IsNPCHeld(RE::FormID a_actorID)
		{
			std::scoped_lock lock(g_npcQueueMutex);
			const auto       it = g_npcHoldUntil.find(a_actorID);
			return it != g_npcHoldUntil.end() && std::chrono::steady_clock::now() < it->second;
		}

		// Ends expired holds and queues those NPCs for a fresh inspection.
		void ReleaseExpiredNPCHolds()
		{
			std::vector<RE::FormID> released;
			{
				std::scoped_lock lock(g_npcQueueMutex);
				if (g_npcHoldUntil.empty()) {
					return;
				}
				const auto now = std::chrono::steady_clock::now();
				for (auto it = g_npcHoldUntil.begin(); it != g_npcHoldUntil.end();) {
					if (now >= it->second) {
						released.push_back(it->first);
						it = g_npcHoldUntil.erase(it);
					} else {
						++it;
					}
				}
			}
			for (const auto id : released) {
				EnqueueNPCUpdate(id);
			}
		}

		// bEnableFemaleNPCs / bEnableMaleNPCs, by the actor base's sex.
		bool PassesNPCSexFilter(RE::Actor* a_actor)
		{
			const bool female = Settings::IsEnableFemaleNPCs();
			const bool male = Settings::IsEnableMaleNPCs();
			if (female && male) {
				return true;
			}
			const auto* base = a_actor ? a_actor->GetActorBase() : nullptr;
			if (!base) {
				return false;
			}
			return base->GetSex() == RE::SEX::kFemale ? female : male;
		}

		bool IsEligibleNPC(RE::Actor* a_actor, RE::PlayerCharacter* a_player, bool a_checkDistance = true)
		{
			if (!Settings::IsEnabled() || !Settings::IsEnableNPCs() || !a_actor || a_actor->IsPlayerRef()) {
				return false;
			}
			if (a_actor->IsDisabled() || a_actor->IsDeleted() || a_actor->IsDead()) {
				return false;
			}
			if (Settings::IsFollowersOnly() && !a_actor->IsPlayerTeammate()) {
				return false;
			}
			if (!a_actor->Get3D(false) || !a_actor->GetFaceNodeSkinned() || !a_actor->GetActorBase()) {
				return false;
			}
			if (!PassesNPCSexFilter(a_actor)) {
				return false;
			}
			if (StrandHairCompat::DrawsHairOf(a_actor)) {
				return false;
			}
			auto* race = a_actor->GetRace();
			if (!race || !race->data.flags.any(RE::RACE_DATA::Flag::kFaceGenHead)) {
				return false;
			}
			if (a_checkDistance && a_player) {
				const float maxDist = Settings::GetMaxNPCDistance();
				if ((a_actor->GetPosition() - a_player->GetPosition()).SqrLength() > maxDist * maxDist) {
					return false;
				}
			}
			return true;
		}

		void LogInspectionResult(const HairDiscovery::ActorInspectionResult& a_res, const char* a_reason)
		{
			if (!a_res.isPlayer && !Settings::IsDebugLogging()) {
				return;
			}

			logs::info(
				"[Inspect:{}] actor=0x{:08X} ('{}', player={}) | policy={} | headgear='{}' (0x{:08X}) | DHH={} | candidates={} (total={}, staticSkipped={}, proxySkipped={})",
				a_reason,
				a_res.actorFormID,
				a_res.actorName,
				a_res.isPlayer,
				HeadgearInterop::PolicyToString(a_res.headgearStatus.policy),
				a_res.headgearStatus.activeHeadgearName.empty() ? "<none>" : a_res.headgearStatus.activeHeadgearName,
				a_res.headgearStatus.activeHeadgearFormID,
				HeadgearInterop::DhhStatusToString(HeadgearInterop::GetDhhStatus()),
				a_res.candidateShapes.size(),
				a_res.allShapeReports.size(),
				a_res.skippedStaticCount,
				a_res.skippedProxyCount);

			if (!Settings::IsDebugLogging() && a_reason && std::string_view(a_reason) == kMenuRefreshReason) {
				return;
			}

			if (a_res.headEllipsoid.valid) {
				logs::info(
					"  [HeadEllipsoid] src='{}' center=({:.2f}, {:.2f}, {:.2f}) radii=({:.2f}, {:.2f}, {:.2f})",
					a_res.headEllipsoid.sourceName,
					a_res.headEllipsoid.center.x,
					a_res.headEllipsoid.center.y,
					a_res.headEllipsoid.center.z,
					a_res.headEllipsoid.radii.x,
					a_res.headEllipsoid.radii.y,
					a_res.headEllipsoid.radii.z);
			}

			std::array<Math::Vec3, HairDiscovery::SkeletonBoneCache::kBoneCount> bonePos{};
			std::array<bool, HairDiscovery::SkeletonBoneCache::kBoneCount>       boneValid{};
			a_res.bones.SampleHeadSpacePositions(bonePos, boneValid);

			std::string boneSummary;
			for (std::size_t i = 0; i < HairDiscovery::SkeletonBoneCache::kBoneCount; ++i) {
				if (!boneValid[i]) {
					continue;
				}
				if (!boneSummary.empty()) {
					boneSummary += ", ";
				}
				const auto id = static_cast<HairDiscovery::CollisionBoneId>(i);
				boneSummary += std::format(
					"{}=({:.1f},{:.1f},{:.1f})",
					HairDiscovery::CollisionBoneLabel(id),
					bonePos[i].x,
					bonePos[i].y,
					bonePos[i].z);
			}
			logs::info("  [CollisionBones] {}", boneSummary.empty() ? "<none>" : boneSummary);

			const auto& bs = a_res.bodySurface;
			auto sampleGridR = [&](float a_zt, float a_thetaDeg) -> float {
				if (!bs.torsoGrid.valid) {
					return 0.0f;
				}
				constexpr std::size_t kRows = Physics::TorsoSurfaceGrid::kZRows;
				constexpr std::size_t kCols = Physics::TorsoSurfaceGrid::kThetaCols;
				const float           fz = (a_zt - Physics::TorsoSurfaceGrid::kZMin) / Physics::TorsoSurfaceGrid::kZStep;
				const auto            row = static_cast<std::size_t>(std::clamp(std::lround(fz), 0L, static_cast<long>(kRows - 1)));
				float                 u = (a_thetaDeg + 180.0f) * (static_cast<float>(kCols) / 360.0f);
				u = u - std::floor(u / static_cast<float>(kCols)) * static_cast<float>(kCols);
				const auto col = static_cast<std::size_t>(std::floor(u + 0.5f)) % kCols;
				return bs.torsoGrid.radii[row * kCols + col];
			};
			auto sampleFwdOff = [&](float a_zt) -> float {
				if (!bs.torsoGrid.valid) {
					return 0.0f;
				}
				constexpr std::size_t kRows = Physics::TorsoSurfaceGrid::kZRows;
				const float           fz = (a_zt - Physics::TorsoSurfaceGrid::kZMin) / Physics::TorsoSurfaceGrid::kZStep;
				const auto            row = static_cast<std::size_t>(std::clamp(std::lround(fz), 0L, static_cast<long>(kRows - 1)));
				return bs.torsoGrid.spineFwdOffset[row];
			};
			logs::info(
				"  [BodySurface] valid={} armor={} shapes={} verts={} torsoSamples={} limbSamples={} | maxR={:.1f} z=[{:.1f}..{:.1f}] | fwdOff=({:.1f}/{:.1f}/{:.1f}/{:.1f}) frontR=({:.1f}/{:.1f}/{:.1f}/{:.1f}) backR=({:.1f}/{:.1f}/{:.1f}/{:.1f}) | neckR={:.1f} shldR=({:.1f}/{:.1f} dz={:.1f}/{:.1f}) pauldR=({:.1f}/{:.1f}) armR=({:.1f}/{:.1f}) foreR=({:.1f}/{:.1f}) breastR=({:.1f}/{:.1f})",
				bs.valid,
				bs.hasEquippedBodyArmor,
				bs.extractedShapes,
				bs.extractedVerts,
				bs.torsoSamples,
				bs.limbSamples,
				bs.torsoGrid.maxRadius,
				bs.torsoGrid.activeZMin,
				bs.torsoGrid.activeZMax,
				sampleFwdOff(-6.0f),
				sampleFwdOff(-16.0f),
				sampleFwdOff(-28.0f),
				sampleFwdOff(-40.0f),
				sampleGridR(-6.0f, 90.0f),
				sampleGridR(-16.0f, 90.0f),
				sampleGridR(-28.0f, 90.0f),
				sampleGridR(-40.0f, 90.0f),
				sampleGridR(-6.0f, -90.0f),
				sampleGridR(-16.0f, -90.0f),
				sampleGridR(-28.0f, -90.0f),
				sampleGridR(-40.0f, -90.0f),
				bs.neck.valid ? bs.neck.radius : 0.0f,
				bs.lShoulder.valid ? bs.lShoulder.radius : 0.0f,
				bs.rShoulder.valid ? bs.rShoulder.radius : 0.0f,
				bs.lShoulder.valid ? bs.lShoulder.upOffset : 0.0f,
				bs.rShoulder.valid ? bs.rShoulder.upOffset : 0.0f,
				bs.lPauldron.valid ? bs.lPauldron.radius : 0.0f,
				bs.rPauldron.valid ? bs.rPauldron.radius : 0.0f,
				bs.lUpperArm.valid ? bs.lUpperArm.radius : 0.0f,
				bs.rUpperArm.valid ? bs.rUpperArm.radius : 0.0f,
				bs.lForearm.valid ? bs.lForearm.radius : 0.0f,
				bs.rForearm.valid ? bs.rForearm.radius : 0.0f,
				bs.lBreast.valid ? bs.lBreast.radius : 0.0f,
				bs.rBreast.valid ? bs.rBreast.radius : 0.0f);

			{
				constexpr auto kNeck = static_cast<std::size_t>(HairDiscovery::CollisionBoneId::kNeck);
				constexpr auto kSpine2 = static_cast<std::size_t>(HairDiscovery::CollisionBoneId::kSpine2);
				const auto     frame = ColliderRig::ResolveBindHeadFrame(bonePos, boneValid, &bs);
				const auto     restNeck = RestFrame::TorsoLocalToHead(frame, {});
				std::string    liveLean = "n/a";
				if (boneValid[kNeck] && boneValid[kSpine2]) {
					const Math::Vec3 up = (bonePos[kNeck] - bonePos[kSpine2]).Normalized();
					liveLean = std::format("{:.1f}", std::atan2(up.y, up.z) * 57.29578f);
				}
				logs::info(
					"  [RestFrame] source={} | restLean={:.1f}deg liveLean={}deg | restNeck=({:.1f},{:.1f},{:.1f}){}",
					frame.fromSkin ? bs.bindHeadSource : std::string("canonical"),
					RestFrame::TorsoLeanDeg(frame),
					liveLean,
					restNeck.x,
					restNeck.y,
					restNeck.z,
					bs.neckLockDrift > 0.05f ? std::format(" | neck locked (animation moved it {:.2f})", bs.neckLockDrift) : std::string{});
			}

			for (const auto& s : a_res.allShapeReports) {
				std::string nonHeadStr;
				for (std::size_t i = 0; i < s.nonHeadBoneNames.size(); ++i) {
					if (i > 0) {
						nonHeadStr += ",";
					}
					nonHeadStr += s.nonHeadBoneNames[i];
				}
				logs::info(
					"  [Shape] '{}' status={}{} | {} verts={} tris={} rawIdx={} triList={} | bones={} ({}{}) | weights={} | headAABB=({:.1f},{:.1f},{:.1f})..({:.1f},{:.1f},{:.1f}) | roughHang={:.1f} | hairline={}",
					s.shapeName,
					HairDiscovery::SkipReasonToString(s.skipReason),
					s.skipDetail ? std::format(" ({})", s.skipDetail) : std::string{},
					s.isStatic ? "static" : "dynamic",
					s.vertexCount,
					s.triangleCount,
					s.hasRawIndexData,
					s.hasTriList,
					s.boneCount,
					s.isMultiBone ? "multiBone:" : "pureHead",
					s.isMultiBone ? nonHeadStr : "",
					HairDiscovery::WeightSourceToString(s.weightSource),
					s.headSpaceAABB.IsValid() ? s.headSpaceAABB.min.x : 0.0f,
					s.headSpaceAABB.IsValid() ? s.headSpaceAABB.min.y : 0.0f,
					s.headSpaceAABB.IsValid() ? s.headSpaceAABB.min.z : 0.0f,
					s.headSpaceAABB.IsValid() ? s.headSpaceAABB.max.x : 0.0f,
					s.headSpaceAABB.IsValid() ? s.headSpaceAABB.max.y : 0.0f,
					s.headSpaceAABB.IsValid() ? s.headSpaceAABB.max.z : 0.0f,
					s.roughHangDepth,
					s.isLikelyHairlineCompanion);
			}
		}

		void CleanupActorState(RE::FormID a_actorID, const char* a_reason)
		{
			if (a_actorID == 0) {
				return;
			}
			bool removed = false;
			{
				std::scoped_lock lock(g_trackerMutex);
				removed = g_trackedActors.erase(a_actorID) > 0;
			}
			MeshUpdater::CleanupActor(a_actorID);
			HeadgearInterop::SendInteropRelease(a_actorID, nullptr);
			HeadgearInterop::CleanupActor(a_actorID);

			if (removed && Settings::IsDebugLogging()) {
				logs::info("[Cleanup:{}] Released actor 0x{:08X}", a_reason, a_actorID);
			}
		}

		void CleanupAllNPCs(RE::FormID a_playerFormID)
		{
			std::vector<RE::FormID> npcIDs;
			{
				std::scoped_lock lock(g_trackerMutex);
				for (const auto& [id, _] : g_trackedActors) {
					if (id != a_playerFormID) {
						npcIDs.push_back(id);
					}
				}
				for (const auto id : npcIDs) {
					g_trackedActors.erase(id);
				}
			}
			for (const auto id : npcIDs) {
				HeadgearInterop::CleanupActor(id);
			}
			MeshUpdater::CleanupAllNPCs(a_playerFormID);
		}

		// Player hair physics is off (bEnablePlayer): the hair goes back to what the game made and is no longer
		// tracked. Companion mode with Dynamic Helmet Hair ends on the next frame (IsCompanionEnabled).
		void ReleasePlayerHair(RE::FormID a_playerID, const char* a_reason)
		{
			bool tracked = false;
			{
				std::scoped_lock lock(g_trackerMutex);
				tracked = g_trackedActors.contains(a_playerID);
			}
			if (!tracked) {
				MeshUpdater::CleanupActor(a_playerID);
				return;
			}
			CleanupActorState(a_playerID, a_reason);
			{
				std::scoped_lock lock(g_diagMutex);
				g_playerDiagSnapshot.hasPlayerSnapshot = false;
				g_playerDiagSnapshot.playerShapes.clear();
			}
			logs::info("[{}] Player hair physics is off ({}): player hair restored and released", a_reason, Settings::IsEnablePlayer() ? "StrandHair draws this hair" : "bEnablePlayer=false");
		}

		void DisableAllOnMainThread()
		{
			ClearNPCQueue();
			std::vector<RE::FormID> trackedIDs;
			{
				std::scoped_lock lock(g_trackerMutex);
				trackedIDs.reserve(g_trackedActors.size());
				for (const auto& [id, _] : g_trackedActors) {
					trackedIDs.push_back(id);
				}
				g_trackedActors.clear();
			}
			MeshUpdater::ClearAllBackups();
			for (const auto id : trackedIDs) {
				HeadgearInterop::SendInteropRelease(id, nullptr);
			}
			HeadgearInterop::ClearAll();
		}

		// -----------------------------------------------------------------------------------------
		// Dynamic Helmet Hair companion mode (stock DHH, player only: DHP never writes NPC hair)
		//
		// DHH and DHP both write the hair's dynamicData. DHH captures its "originals" from whatever the hair
		// holds when it first fits, writes its fit once, and re-applies it whenever the vertex it pushed
		// furthest (its sentinel) moves. So DHP:
		//   1. yields when the headgear changes: writes its own rest pose back first (so DHH fits the real
		//      hair) and stops writing;
		//   2. waits until DHH's write has settled, then adopts what DHH left as its rest pose, holding the
		//      vertices DHH placed (and DHH's sentinel exactly) and simulating everything else;
		//   3. never overwrites a write it did not make: an unknown change starts a new hand-off.
		// -----------------------------------------------------------------------------------------
		constexpr double               kYieldMinWaitDhhChange = 0.60;
		constexpr double               kYieldMinWaitForeign = 0.30;
		constexpr double               kYieldSettleSeconds = 0.25;
		constexpr double               kYieldWaitForFitSeconds = 3.0;
		constexpr double               kYieldHardCapSeconds = 12.0;
		constexpr std::size_t          kReapplyEscalateCount = 3;
		constexpr std::uint32_t        kIdleRewritesBeforeTolerate = 2;
		constexpr double               kReapplyWindowSeconds = 2.0;
		constexpr std::uint32_t        kMaxPinEscalation = 4;
		constexpr std::array<float, 4> kEscalationSlack{ 0.05f, 0.6f, 1.5f, 3.0f };

		struct CompanionState
		{
			bool                           enabled{ false };
			bool                           yielding{ false };
			double                         yieldFirstStart{ 0.0 };
			double                         minWait{ kYieldMinWaitDhhChange };
			double                         waitForFit{ 0.0 };
			DhhCompat::Core::SettleTracker settle;
			std::uint64_t                  yieldStartHash{ 0 };
			bool                           changedDuringYield{ false };
			std::string                    yieldReason;
			bool                           hasAdopted{ false };
			std::uint64_t                  adoptedSignature{ 0 };
			DhhCompat::DhhState            adoptedState{ DhhCompat::DhhState::kNotHandled };
			std::uint32_t                  escalation{ 0 };
			std::deque<double>             reapplyTimes;
			std::uint64_t                  quickSignature{ 0 };
			std::uint32_t                  idleRewrites{ 0 };  // HairRewritten hand-offs in a row under one DHH decision
			bool                           toleratingForeign{ false };
			DhhCompanionDiag               diag;
		};

		struct CompanionFitStats
		{
			std::uint32_t shapes{ 0 };
			std::uint32_t verts{ 0 };
			std::uint32_t pinned{ 0 };
			std::uint32_t dhhPlaced{ 0 };
			std::uint32_t cutoutTucked{ 0 };
			std::uint32_t smoothed{ 0 };
			bool          allTrusted{ true };
			bool          needYield{ false };
		};

		std::mutex        g_companionMutex;
		CompanionState    g_companion;
		std::atomic<bool> g_companionWritesBlocked{ false };
		std::atomic<bool> g_companionAdopting{ false };

		void InspectActorNow(RE::Actor* a_actor, const char* a_reason);
		void SchedulePlayerRefresh(const char* a_reason, bool a_clearAll);

		double NowSeconds() noexcept
		{
			return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
		}

		// With player hair physics off DHP leaves the player's hair to the game and to DHH alone.
		bool IsCompanionEnabled() noexcept
		{
			return Settings::IsEnabled() && Settings::IsEnablePlayer() && !g_playerHasStrands.load(std::memory_order_acquire) && HeadgearInterop::IsDhhCompanionMode();
		}

		// Cheap per-frame change detector for the head slots DHH watches (worn item, displayed addon, its 3D).
		std::uint64_t ComputeQuickHeadSignature(RE::Actor* a_actor)
		{
			std::uint64_t hash = 0xcbf29ce484222325ULL;
			const auto&   biped = a_actor ? a_actor->GetBiped(false) : nullptr;
			if (!biped) {
				return hash;
			}
			auto mix = [&](std::uint64_t a_val) {
				hash ^= a_val;
				hash *= 0x100000001b3ULL;
			};
			constexpr std::array<std::uint32_t, 4> kSlots{
				RE::BIPED_OBJECTS::kHead,
				RE::BIPED_OBJECTS::kHair,
				RE::BIPED_OBJECTS::kLongHair,
				RE::BIPED_OBJECTS::kCirclet
			};
			for (const auto slot : kSlots) {
				const auto& obj = biped->objects[slot];
				auto*       clone = obj.partClone.get();
				mix(reinterpret_cast<std::uintptr_t>(obj.item));
				mix(reinterpret_cast<std::uintptr_t>(obj.addon));
				mix(reinterpret_cast<std::uintptr_t>(clone));
				mix((clone && !clone->GetAppCulled()) ? 1u : 0u);
			}
			return hash;
		}

		void CompanionResetLocked(CompanionState& a_c)
		{
			const bool enabled = a_c.enabled;
			auto       diag = a_c.diag;
			a_c = CompanionState{};
			a_c.enabled = enabled;
			a_c.diag.active = enabled;
			a_c.diag.phase = enabled ? "Following Dynamic Helmet Hair" : "Off";
			a_c.diag.handoffs = diag.handoffs;
			a_c.diag.foreignWrites = diag.foreignWrites;
			a_c.diag.dhhReapplies = diag.dhhReapplies;
		}

		// Hands the hair to DHH: stops every DHP write (and optionally puts DHP's rest pose back first so DHH
		// captures the real hair), then waits for DHH's write to settle.
		void CompanionBeginYield(RE::FormID a_playerID, const char* a_reason, bool a_restorePristine, double a_minWait, double a_waitForFit)
		{
			bool alreadyYielding = false;
			{
				std::scoped_lock lock(g_companionMutex);
				if (!g_companion.enabled) {
					return;
				}
				alreadyYielding = g_companion.yielding;
			}

			g_companionWritesBlocked.store(true, std::memory_order_release);
			MeshUpdater::SetWriteSuspended(a_playerID, true);
			if (a_restorePristine && !alreadyYielding) {
				MeshUpdater::RestoreActorHair(a_playerID);  // confirmed rest poses only
			}
			const std::uint64_t hash = MeshUpdater::HashActorShapes(a_playerID);
			const double        now = NowSeconds();

			std::scoped_lock lock(g_companionMutex);
			auto&            c = g_companion;
			const bool isNewHairCapture = (a_reason && std::string_view(a_reason) == "NewHairUnderDhhFit");
			if (!c.yielding) {
				c.yielding = true;
				c.yieldFirstStart = now;
				c.changedDuringYield = false;
				c.yieldStartHash = hash;
				c.minWait = a_minWait;
				c.waitForFit = a_waitForFit;
			} else {
				if (isNewHairCapture) {
					// A brand-new hair appeared (e.g. RaceMenu switch): give DHH a full fresh settle window.
					c.yieldFirstStart = now;
				}
				c.minWait = (std::max)(c.minWait, a_minWait);
				c.waitForFit = (std::max)(c.waitForFit, a_waitForFit);
			}
			c.settle.Begin(now);
			c.yieldReason = a_reason ? a_reason : "?";
			c.diag.phase = "Waiting for Dynamic Helmet Hair";
			++c.diag.handoffs;
			if (Settings::IsDebugLogging() || !alreadyYielding) {
				logs::info(
					"[DhhCompanion] Yielding hair to Dynamic Helmet Hair ({}; restore={}, waitForFit={:.1f}s)",
					c.yieldReason,
					a_restorePristine && !alreadyYielding,
					c.waitForFit);
			}
		}

		Physics::EllipsoidCollider MakeHelmetShell(
			const DhhCompat::FitContext&      a_fit,
			const Physics::EllipsoidCollider& a_head)
		{
			Physics::EllipsoidCollider shell;
			if (!a_fit.helmetAabb.IsValid()) {
				return shell;
			}
			const auto& aabb = a_fit.helmetAabb;
			shell.valid = true;
			shell.center = a_head.valid ? a_head.center : aabb.Centroid();
			float rx = (std::max)((aabb.max.x - aabb.min.x) * 0.5f, 1.0f);
			float ry = (std::max)((aabb.max.y - aabb.min.y) * 0.5f, 1.0f);
			float rz = (std::max)((aabb.max.z - aabb.min.z) * 0.5f, 1.0f);
			// Prevent decorative horns, crests, tall brims, and neck flares from inflating the shell ellipsoid
			// into a giant forcefield around the shoulders and face.
			if (a_fit.rim.valid) {
				std::vector<float> rimRadii;
				rimRadii.reserve(DhhCompat::Core::RimProfile::kBins);
				for (std::size_t b = 0; b < DhhCompat::Core::RimProfile::kBins; ++b) {
					if (a_fit.rim.hasRim[b] && a_fit.rim.rimT[b] > 1.5f) {
						rimRadii.push_back(a_fit.rim.rimT[b]);
					}
				}
				if (!rimRadii.empty()) {
					std::nth_element(rimRadii.begin(), rimRadii.begin() + rimRadii.size() / 2, rimRadii.end());
					const float medR = rimRadii[rimRadii.size() / 2] + 0.6f;
					rx = (std::min)(rx, medR);
					ry = (std::min)(ry, medR + 0.6f);
				}
			}
			if (a_head.valid) {
				rx = (std::min)(rx, a_head.radii.x + 2.2f);
				ry = (std::min)(ry, a_head.radii.y + 2.4f);
				rz = (std::min)(rz, a_head.radii.z + 2.5f);
			}
			shell.radii = { rx, ry, rz };
			return shell;
		}

		// Adopts DHH's fitted pose as the simulation rest pose of every simulated shape of the actor.
		CompanionFitStats CompanionApplyFit(
			RE::FormID                       a_actorID,
			const DhhCompat::FitContext&     a_fit,
			std::vector<SimulatedHairGroup>& a_groups,
			const Physics::ColliderSet&      a_restColliders,
			bool                             a_preferStoredFit,
			std::uint32_t                    a_escalation)
		{
			CompanionFitStats stats;
			const auto        settings = DhhCompat::GetSettings();
			auto              params = DhhCompat::Core::MakePinParams(settings, a_fit.origin, a_fit.hoodMode, false);
			params.surfaceSlack = kEscalationSlack[(std::min)(static_cast<std::size_t>(a_escalation), kEscalationSlack.size() - 1)];
			const bool                     pinAll = a_escalation >= kMaxPinEscalation;
			const auto                     shell = MakeHelmetShell(a_fit, a_restColliders.head);
			const auto                     helmet = std::make_shared<const DhhCompat::Core::TriangleBVH>(a_fit.helmet);
			const std::vector<Math::Vec3>  noRest;
			float                          rimMinZ = -100.0f;  // of the helmet, the same for every mesh

			// a_strands: collects what shapes the guides; null for a mesh that only follows others.
			auto fitShape = [&](RE::BSTriShape* a_shape, const Analysis::AnalyzedHairAsset& a_asset, std::vector<Physics::FittedMesh>* a_strands) {
				MeshUpdater::CompanionShapeData sd;
				if (!a_shape ||
				    !MeshUpdater::GetCompanionShapeData(a_actorID, a_shape, a_preferStoredFit, sd) ||
				    sd.vertexCount != a_asset.bindings.size()) {
					return;
				}
				if (a_preferStoredFit && !sd.fromStoredFit && sd.everWritten) {
					// No stored fit and the buffer holds DHP's own frames: DHH's fit has to be re-read.
					stats.needYield = true;
					return;
				}
				const auto rawFittedSkin = sd.fittedSkin;
				const auto rawFittedHead = sd.fittedHead;
				const auto& pristineRef = sd.pristineTrusted ? sd.pristineHead : noRest;

				auto pins = DhhCompat::Core::ComputeHeadgearPins(
					a_fit.helmet,
					a_fit.rim,
					a_fit.helmetAabb,
					params,
					pristineRef,
					sd.fittedHead);

				if (!a_fit.hoodMode) {
					std::vector<DhhCompat::Core::MeshEdgeRef> edgeRefs;
					if (sd.pristineTrusted && !a_asset.meshEdges.empty()) {
						edgeRefs.reserve(a_asset.meshEdges.size());
						for (const auto& e : a_asset.meshEdges) {
							edgeRefs.push_back({ e.u, e.v, e.restLen });
						}
					}
					const auto refStats = DhhCompat::Core::RefineHeadgearFit(
						a_fit.cutouts,
						a_fit.helmet,
						params,
						pristineRef,
						edgeRefs,
						a_restColliders.head.valid,
						a_restColliders.head.center,
						a_restColliders.head.radii,
						sd.fittedHead,
						pins);
					stats.cutoutTucked += refStats.cutoutTuckedVerts;
					stats.smoothed += refStats.smoothedVerts;

					// Convert ONLY refined vertices back to skin space so DHH's sentinel & untouched verts stay bit-exact.
					for (std::uint32_t v = 0; v < sd.vertexCount; ++v) {
						if ((sd.fittedHead[v] - rawFittedHead[v]).LengthSq() > 1e-10f) {
							sd.fittedSkin[v] = sd.headToSkin.ApplyPoint(sd.fittedHead[v]);
						}
					}
				}

				if (pinAll) {
					std::fill(pins.pins.begin(), pins.pins.end(), 1.0f);
					pins.fullyPinnedVerts = sd.vertexCount;
				}
				if (!MeshUpdater::SetInteropOverride(a_actorID, a_shape, sd.fittedHead, sd.fittedSkin, pins.pins, a_fit.hoodMode, &rawFittedSkin, { helmet, params.origin, params.activeMargin })) {
					return;
				}
				++stats.shapes;
				stats.verts += sd.vertexCount;
				stats.pinned += pins.fullyPinnedVerts;
				stats.dhhPlaced += pins.dhhPlacedVerts;
				stats.allTrusted = stats.allTrusted && sd.pristineTrusted;
				rimMinZ = pins.rimMinZ;
				if (a_strands) {
					a_strands->push_back({ &a_asset, std::move(sd.pristineHead), std::move(sd.fittedHead), std::move(pins.pins) });
				}
			};

			for (auto& grp : a_groups) {
				std::vector<Physics::FittedMesh> strands;
				fitShape(grp.primaryShape.get(), *grp.primaryAsset, &strands);
				for (const auto& comp : grp.companions) {
					fitShape(comp.shape.get(), *comp.asset, FollowsOtherMesh(*comp.asset) ? nullptr : &strands);
				}
				if (strands.empty()) {
					grp.solver.ClearHeadgearOverride(a_restColliders);
				} else {
					grp.solver.SetHeadgearOverride(
						Physics::BuildHeadgearOverrideFromPose(strands, a_fit.hoodMode, shell.valid, shell, rimMinZ),
						a_restColliders);
				}
			}
			return stats;
		}

		// Takes the hair back once DHH has settled.
		void CompanionAdopt(RE::PlayerCharacter* a_player)
		{
			const RE::FormID playerID = a_player->GetFormID();
			const auto       view = DhhCompat::EvaluateActor(a_player);
			const bool       fitted = (view.state == DhhCompat::DhhState::kFitted);
			const auto       resolve = MeshUpdater::ResolvePristineAfterYield(playerID, fitted);

			std::string reason;
			bool        changed = false;
			double      waited = 0.0;
			bool        tolerate = false;
			bool        tolerateChanged = false;
			{
				std::scoped_lock lock(g_companionMutex);
				auto&            c = g_companion;
				reason = c.yieldReason;
				changed = c.changedDuringYield;
				waited = NowSeconds() - c.yieldFirstStart;
				c.yielding = false;
				// The hair keeps being rewritten while DHH's decision stays the same: DHH only re-fits when that
				// decision changes, so the writer is not DHH. Hand-offs to it would only repeat, so its writes are
				// overwritten until DHH's decision changes.
				const bool sameDecision = c.hasAdopted && c.adoptedSignature == view.signature;
				if (!sameDecision || reason != "HairRewritten") {
					c.idleRewrites = 0;
				} else {
					++c.idleRewrites;
				}
				tolerate = c.idleRewrites >= kIdleRewritesBeforeTolerate;
				tolerateChanged = (tolerate != c.toleratingForeign);
				c.toleratingForeign = tolerate;
				if (!c.hasAdopted || c.adoptedSignature != view.signature) {
					c.escalation = 0;
					c.reapplyTimes.clear();
				}
				c.hasAdopted = true;
				c.adoptedSignature = view.signature;
				c.adoptedState = view.state;
				c.diag.dhhState = DhhCompat::StateToString(view.state);
			}

			if (tolerateChanged) {
				MeshUpdater::SetForeignWritesTolerated(playerID, tolerate);
				if (tolerate) {
					logs::info(
						"[DhhCompanion] The hair keeps being rewritten while Dynamic Helmet Hair's decision is unchanged; "
						"overwriting those writes until DHH's decision changes");
				}
			}

			g_companionAdopting.store(true, std::memory_order_release);
			InspectActorNow(a_player, "DHH:HandBack");
			g_companionAdopting.store(false, std::memory_order_release);

			bool reYield = false;
			{
				std::scoped_lock lock(g_companionMutex);
				reYield = g_companion.yielding;
			}
			if (!reYield) {
				MeshUpdater::ResetBaselines(playerID);
				MeshUpdater::SetWriteSuspended(playerID, false);
				g_companionWritesBlocked.store(false, std::memory_order_release);
			}

			logs::info(
				"[DhhCompanion] Took hair back after {:.2f}s ({}): DHH={} headgear='{}' changed={} | rest pose: {} recaptured, {} confirmed, {} unconfirmed{}",
				waited,
				reason,
				DhhCompat::StateToString(view.state),
				view.activeHeadgear ? view.activeHeadgear->GetName() : "<none>",
				changed,
				resolve.recaptured,
				resolve.upgraded,
				resolve.untrusted,
				reYield ? " | waiting again" : "");
		}

		// Before the game's player update (and so before DHH's own per-frame check): catch a head-slot change
		// early enough to put DHP's rest pose back before DHH captures its originals.
		void CompanionPreUpdate(RE::PlayerCharacter* a_player)
		{
			if (!a_player) {
				return;
			}
			bool enabled = false;
			{
				std::scoped_lock lock(g_companionMutex);
				enabled = g_companion.enabled;
			}
			if (!enabled) {
				return;
			}

			const std::uint64_t quick = ComputeQuickHeadSignature(a_player);
			bool                quickChanged = false;
			{
				std::scoped_lock lock(g_companionMutex);
				quickChanged = (quick != g_companion.quickSignature);
				g_companion.quickSignature = quick;
			}
			if (!quickChanged) {
				return;
			}

			const auto view = DhhCompat::EvaluateActor(a_player);
			bool       differs = false;
			bool       yielding = false;
			{
				std::scoped_lock lock(g_companionMutex);
				differs = !g_companion.hasAdopted || view.signature != g_companion.adoptedSignature;
				yielding = g_companion.yielding;
			}
			if (differs && view.state != DhhCompat::DhhState::kNotHandled) {
				CompanionBeginYield(
					a_player->GetFormID(),
					"HeadSlot3DChanged",
					!yielding,
					kYieldMinWaitDhhChange,
					view.state == DhhCompat::DhhState::kFitted ? kYieldWaitForFitSeconds : 0.0);
			}
		}

		// After the game's (and DHH's) player update, before DHP simulates.
		void CompanionPostUpdate(RE::PlayerCharacter* a_player)
		{
			if (!a_player) {
				return;
			}
			const RE::FormID playerID = a_player->GetFormID();
			const bool       enabled = IsCompanionEnabled();

			bool wasEnabled = false;
			{
				std::scoped_lock lock(g_companionMutex);
				wasEnabled = g_companion.enabled;
				if (wasEnabled != enabled) {
					g_companion.enabled = enabled;
					CompanionResetLocked(g_companion);
				}
			}
			if (wasEnabled != enabled) {
				MeshUpdater::SetCompanionMode(playerID, enabled);
				MeshUpdater::SetWriteSuspended(playerID, false);
				g_companionWritesBlocked.store(false, std::memory_order_release);
				logs::info("[DhhCompanion] Companion mode {}", enabled ? "on (stock Dynamic Helmet Hair)" : "off");
				SchedulePlayerRefresh(enabled ? "DHH:CompanionOn" : "DHH:CompanionOff", false);
				return;
			}
			if (!enabled) {
				return;
			}

			const std::uint64_t frame = g_frameCounter.load(std::memory_order_relaxed);
			const double        now = NowSeconds();

			if ((frame % 60u) == 0u && DhhCompat::ReloadMcmIfChanged()) {
				SchedulePlayerRefresh("DHH:SettingsChanged", false);
			}

			// 1. Someone rewrote the hair (normally DHH re-fitting): hand over again.
			if (MeshUpdater::ConsumeForeignWrite(playerID)) {
				{
					std::scoped_lock lock(g_companionMutex);
					++g_companion.diag.foreignWrites;
				}
				CompanionBeginYield(playerID, "HairRewritten", false, kYieldMinWaitForeign, 0.0);
			}

			// 2. DHH keeps re-applying its fit: its sentinel is not held. Tighten the pins.
			if (const auto reapplies = MeshUpdater::ConsumeDhhReapplies(playerID); reapplies > 0) {
				bool          escalate = false;
				std::uint32_t level = 0;
				{
					std::scoped_lock lock(g_companionMutex);
					auto&            c = g_companion;
					c.diag.dhhReapplies += reapplies;
					for (std::uint32_t i = 0; i < reapplies; ++i) {
						c.reapplyTimes.push_back(now);
					}
					while (!c.reapplyTimes.empty() && (now - c.reapplyTimes.front()) > kReapplyWindowSeconds) {
						c.reapplyTimes.pop_front();
					}
					if (!c.yielding && c.hasAdopted && c.adoptedState == DhhCompat::DhhState::kFitted &&
					    c.reapplyTimes.size() >= kReapplyEscalateCount && c.escalation < kMaxPinEscalation) {
						++c.escalation;
						c.reapplyTimes.clear();
						c.diag.pinEscalation = c.escalation;
						level = c.escalation;
						escalate = true;
					}
				}
				if (escalate) {
					logs::info(
						"[DhhCompanion] Dynamic Helmet Hair keeps re-applying its fit; holding more hair (level {}/{})",
						level,
						kMaxPinEscalation);
					InspectActorNow(a_player, "DHH:HoldMoreHair");
				}
			}

			// 3. DHH's decision for the player changed (polled; equip events and head-slot 3D changes are caught earlier).
			if ((frame % 15u) == 0u) {
				const auto view = DhhCompat::EvaluateActor(a_player);
				bool       startYield = false;
				bool       adoptNow = false;
				{
					std::scoped_lock lock(g_companionMutex);
					auto&            c = g_companion;
					c.diag.dhhState = DhhCompat::StateToString(view.state);
					if (c.yielding && view.state != DhhCompat::DhhState::kFitted) {
						c.waitForFit = 0.0;  // the helmet is off: DHH has no fit to write
					}
					if (!c.yielding && (!c.hasAdopted || view.signature != c.adoptedSignature)) {
						if (!c.hasAdopted && view.state != DhhCompat::DhhState::kFitted) {
							// Nothing for DHH to fit: follow it right away.
							c.hasAdopted = true;
							c.adoptedSignature = view.signature;
							c.adoptedState = view.state;
							adoptNow = true;
						} else {
							startYield = true;
						}
					}
				}
				if (startYield) {
					CompanionBeginYield(
						playerID,
						"DhhStateChanged",
						false,
						kYieldMinWaitDhhChange,
						view.state == DhhCompat::DhhState::kFitted ? kYieldWaitForFitSeconds : 0.0);
				} else if (adoptNow) {
					SchedulePlayerRefresh("DHH:Initial", false);
				}
			}

			// 4. Waiting for DHH: take the hair back once its writes have settled.
			//    While paused in menus (e.g. RaceMenu / SMF), freeze the yield timers so wall-clock menu time
			//    never trips the hard cap before DHH has a chance to run its post-menu fit.
			auto* ui = RE::UI::GetSingleton();
			const bool inPauseMenu =
				(ui && (ui->GameIsPaused() || ui->IsMenuOpen(RE::RaceSexMenu::MENU_NAME))) ||
				g_raceSexMenuOpen.load(std::memory_order_acquire);

			bool ready = false;
			bool yieldingNow = false;
			{
				std::scoped_lock lock(g_companionMutex);
				yieldingNow = g_companion.yielding;
				if (yieldingNow && inPauseMenu) {
					g_companion.yieldFirstStart = now;
					g_companion.settle.Begin(now);
					yieldingNow = false;
				}
			}
			if (yieldingNow) {
				const std::uint64_t hash = MeshUpdater::HashActorShapes(playerID);
				std::scoped_lock    lock(g_companionMutex);
				auto&               c = g_companion;
				if (c.yielding) {
					c.settle.Observe(now, hash);
					if (hash != c.yieldStartHash) {
						c.changedDuringYield = true;
					}
					const double elapsed = c.settle.Elapsed(now);
					const bool   settled = c.settle.Ready(now, c.minWait, kYieldSettleSeconds);
					const bool   fitWaitOver = (c.waitForFit <= 0.0) || c.changedDuringYield || elapsed >= c.waitForFit;
					const bool   hardCap = (now - c.yieldFirstStart) >= kYieldHardCapSeconds;
					ready = (settled && fitWaitOver) || hardCap;
				}
			}
			if (ready) {
				CompanionAdopt(a_player);
			}
		}

		// Forgets any hand-off in progress (load, new game, mod disabled). Companion mode itself is re-evaluated
		// every frame.
		void CompanionReset(bool a_disable)
		{
			{
				std::scoped_lock lock(g_companionMutex);
				if (a_disable) {
					g_companion.enabled = false;
				}
				CompanionResetLocked(g_companion);
			}
			if (a_disable) {
				MeshUpdater::SetCompanionMode(0x14, false);
			}
			MeshUpdater::SetForeignWritesTolerated(0x14, false);
			MeshUpdater::SetWriteSuspended(0x14, false);
			g_companionWritesBlocked.store(false, std::memory_order_release);
		}

		// Hands the hair to the strands of the "AMD TressFX" physics mode, as it is worn now: a_meshes in head-bone space, and where
		// Dynamic Helmet Hair has put them. They go on as they are when nothing about it has changed.
		void WearStrands(
			RE::FormID                                a_actorID,
			bool                                      a_isPlayer,
			const HairDiscovery::ActorInspectionResult& a_found,
			std::vector<Analysis::HairMeshInput>&     a_meshes,
			const std::vector<Analysis::HairPart>&    a_parts,
			std::vector<SimulatedHairGroup>&          a_groups)
		{
			if (a_groups.empty() || !TressFx::IsActive()) {
				return;
			}
			using Bone = HairDiscovery::CollisionBoneId;
			auto&                 group = a_groups.front();
			TressFx::Hair::Wearer wearer;
			TressFx::Look         look;
			wearer.hair = group.primaryShape;
			wearer.head = a_found.bones.bones[static_cast<std::size_t>(Bone::kHead)];
			wearer.chest = a_found.bones.bones[static_cast<std::size_t>(Bone::kSpine2)];
			wearer.player = a_isPlayer;
			look.name = a_found.candidateShapes[group.primaryMesh].shapeName;
			if (a_found.headEllipsoid.valid) {
				// Not to the last digit: a face that is sculpted a little does not make another hairstyle of it.
				const auto rounded = [](const Math::Vec3& a_at) { return Math::Vec3{ std::round(a_at.x * 4) / 4, std::round(a_at.y * 4) / 4, std::round(a_at.z * 4) / 4 }; };
				look.head = { rounded(a_found.headEllipsoid.center), rounded(a_found.headEllipsoid.radii) };
			}
			for (std::size_t k = 0; k < a_meshes.size(); ++k) {
				auto* shape = a_found.candidateShapes[k].shape;
				auto& mesh = look.meshes.emplace_back();
				mesh.rest = std::move(a_meshes[k].headVerts);
				mesh.triangles = std::move(a_meshes[k].triIndices);
				mesh.texture = TressFx::ReadTexture(*shape, mesh.rest.size());
				mesh.asset = a_parts[k].asset;
				(void)MeshUpdater::TryGetFit(a_actorID, shape, mesh.fitted, mesh.held);
				wearer.meshes.emplace_back(shape);
			}
			group.tressFx.Wear(std::move(wearer), std::move(look));
		}

		void InspectActorNow(RE::Actor* a_actor, const char* a_reason)
		{
			if (!Settings::IsEnabled()) {
				DisableAllOnMainThread();
				CompanionReset(true);
				return;
			}
			if (!a_actor) {
				return;
			}

			const RE::FormID actorID = a_actor->GetFormID();
			const bool       isPlayer = a_actor->IsPlayerRef();

			if (isPlayer && (!Settings::IsEnablePlayer() || StrandHairCompat::DrawsHairOf(a_actor))) {
				ReleasePlayerHair(actorID, a_reason);
				return;
			}

			if (!a_actor->Get3D(false) || !a_actor->GetFaceNodeSkinned()) {
				if (!isPlayer) {
					CleanupActorState(actorID, "InspectActorNow:No3D");
				}
				return;
			}

			if (!isPlayer) {
				std::scoped_lock lock(g_trackerMutex);
				const bool       alreadyTracked = g_trackedActors.contains(actorID);
				const auto       maxActors = static_cast<std::size_t>((std::max)(1, Settings::GetMaxSimulatedActors()));
				if (!alreadyTracked && g_trackedActors.size() >= maxActors) {
					return;
				}
			}

			auto res = HairDiscovery::InspectActor(a_actor);

			// Companion mode: DHH can only fit with helmet triangles. Without them it leaves the hair alone (or,
			// for a hood with iHoodHairMode=0, hides it), exactly like DHH's own solver outcome.
			const bool            companion = isPlayer && res.headgearStatus.dhhCompanion && IsCompanionEnabled();
			DhhCompat::FitContext dhhFit;
			if (companion && res.headgearStatus.policy == HeadgearInterop::HeadgearPolicy::kDhhFitted) {
				dhhFit = DhhCompat::BuildFitContext(a_actor, res.faceNode, res.headgearStatus.dhhView);
				if (dhhFit.degradedToHidden) {
					res.headgearStatus.policy = HeadgearInterop::HeadgearPolicy::kHiddenUnderHeadgear;
				} else if (!dhhFit.hasGeometry) {
					res.headgearStatus.policy = HeadgearInterop::HeadgearPolicy::kNormal;
				}
			}
			// A shape first seen while DHH fits it may already carry that fit. Under interop that happens when the
			// hair is created with headgear on (RaceMenu hair change, load, 3D reset): DHH owns a new shape until it
			// is claimed and fits it before the capture.
			const bool interopActive = HeadgearInterop::GetDhhStatus() == HeadgearInterop::DhhStatus::kInteropActive;
			const bool trustCaptures =
				!(companion && res.headgearStatus.dhhView.state == DhhCompat::DhhState::kFitted) &&
				!(isPlayer && interopActive && res.headgearStatus.policy == HeadgearInterop::HeadgearPolicy::kInteropFitted);

			// Headgear is off now: a rest pose captured under the fit would keep the hair helmet-shaped. Rebuild the
			// hair 3D (as RaceMenu does) so the next pass captures the untouched mesh. Nothing is written back.
			if (isPlayer && interopActive && !companion &&
			    res.headgearStatus.policy == HeadgearInterop::HeadgearPolicy::kNormal &&
			    !g_raceSexMenuOpen.load(std::memory_order_acquire) &&
			    MeshUpdater::HasUnconfirmedCaptures(actorID)) {
				const auto now = std::chrono::steady_clock::now();
				if (now - g_lastUnconfirmedRebuild > std::chrono::seconds(3)) {
					g_lastUnconfirmedRebuild = now;
					const std::size_t dropped = MeshUpdater::DropUnconfirmedCaptures(actorID);
					logs::info(
						"[MeshUpdater] Player hair captured under a Dynamic Helmet Hair fit ({} shape(s)); headgear is off, rebuilding hair 3D to re-read its rest pose",
						dropped);
					a_actor->DoReset3D(false);
					return;
				}
			}
			bool       newUnconfirmedCapture = false;
			const char* companionYieldReason = nullptr;

			// NPCs have no companion/interop hand-off: under headgear (DHH fit or not) their hair is left alone.
			const bool canManageHair =
				isPlayer
					? (res.headgearStatus.policy == HeadgearInterop::HeadgearPolicy::kNormal ||
					   res.headgearStatus.policy == HeadgearInterop::HeadgearPolicy::kInteropFitted ||
					   res.headgearStatus.policy == HeadgearInterop::HeadgearPolicy::kDhhFitted)
					: (res.headgearStatus.policy == HeadgearInterop::HeadgearPolicy::kNormal);

			std::vector<RE::BSTriShape*> liveShapes;
			std::unordered_map<const RE::BSTriShape*, std::shared_ptr<const Analysis::AnalyzedHairAsset>> analyzedMap;
			std::vector<SimulatedHairGroup> newSimGroups;
			struct ShapeAnalysisLog
			{
				std::string                                     shapeName;
				std::uint32_t                                   nonHeadWeightedVerts{ 0 };
				bool                                            cacheHit{ false };
				std::shared_ptr<const Analysis::AnalyzedHairAsset> asset;
			};
			std::vector<ShapeAnalysisLog> analysisLogs;

			if (canManageHair) {
				liveShapes.reserve(res.candidateShapes.size());
				for (const auto& s : res.candidateShapes) {
					if (s.shape) {
						liveShapes.push_back(s.shape);
						bool created = false;
						MeshUpdater::CaptureBackup(actorID, res.faceNode, s.shape, s.skinToHeadBone, trustCaptures, &created);
						if (created && !trustCaptures) {
							newUnconfirmedCapture = true;
						}
					}
				}
				MeshUpdater::PruneActorShapes(actorID, liveShapes);

				Analysis::AnalyzerConfig cfg;
				cfg.minHangLength = Settings::GetMinHangLength();
				cfg.enableShortHair = Settings::IsEnableShortHair();
				cfg.enableBangs = Settings::GetBangMotion() > 0.0f;
				cfg.shortHairThreshold = Settings::GetShortHairThreshold();
				cfg.hasSmpStrands = std::ranges::any_of(res.allShapeReports, [](const HairDiscovery::HairShapeReport& a_rep) {
					return a_rep.skipReason == HairDiscovery::SkipReason::kAlreadySmpBones ||
					       a_rep.skipReason == HairDiscovery::SkipReason::kAlreadySmpExtraData;
				});

				const auto&                          shapes = res.candidateShapes;
				std::vector<Analysis::HairMeshInput> meshes;
				meshes.reserve(shapes.size());
				for (const auto& s : shapes) {
					auto& in = meshes.emplace_back();
					in.shapeName = s.shapeName;
					in.headVerts = s.headVerts;
					in.triIndices = s.triIndices;
					in.isHairline = s.isLikelyHairlineCompanion;
					in.hasHeadEllipsoid = res.headEllipsoid.valid;
					in.headCenter = res.headEllipsoid.center;
					in.headRadii = res.headEllipsoid.radii;
				}

				// The meshes of a hair are analyzed together and move with one solver, so they stay together.
				bool       cacheHit = false;
				const auto parts = g_analysisCache.GetOrAnalyze(meshes, cfg, &cacheHit);

				SimulatedHairGroup                 group;
				std::vector<const RE::BSTriShape*> skippedShapes;
				for (std::size_t k = 0; k < shapes.size(); ++k) {
					const auto& part = parts[k];
					if (part.asset->regime == Analysis::HairRegime::kRigidSkip || part.asset->chains.empty()) {
						skippedShapes.push_back(shapes[k].shape);
					} else if (!group.primaryShape && !FollowsOtherMesh(*part.asset)) {
						group.primaryShape.reset(shapes[k].shape);
						group.primaryAsset = part.asset;
						group.primaryMesh = k;
					} else {
						group.companions.push_back({ RE::NiPointer(shapes[k].shape), part.asset, part.copyOf >= 0 ? shapes[part.copyOf].shape : nullptr, k });
					}
					analyzedMap.emplace(shapes[k].shape, part.asset);
					analysisLogs.push_back({ shapes[k].shapeName, shapes[k].nonHeadWeightedVerts, cacheHit, part.asset });
				}
				if (group.primaryShape) {
					// A copy mirrors the mesh it repeats, which has to be written before it.
					std::ranges::stable_partition(group.companions, [](const CompanionEntry& a_c) { return !a_c.copyOf; });
					newSimGroups.push_back(std::move(group));
				}

				const bool isInteropFitted = (res.headgearStatus.policy == HeadgearInterop::HeadgearPolicy::kInteropFitted);
				const bool isDhhFitted = companion && (res.headgearStatus.policy == HeadgearInterop::HeadgearPolicy::kDhhFitted);
				if (!isInteropFitted && !isDhhFitted) {
					MeshUpdater::ClearInteropOverride(actorID);
				}

				// Solvers for every managed actor; the headgear fit hand-off below only ever applies to the player.
				{
					const float                collisionMargin = Settings::GetCollisionMargin();
					Math::Transform            headWorld{};
					const Physics::ColliderSet restColliders = ColliderRig::BuildNeutralRestColliders(
						res.headEllipsoid,
						res.bones,
						&headWorld,
						&res.bodySurface);
					MeshUpdater::CalibrateActorBodyRest(actorID, restColliders, true);
					{
						std::scoped_lock lock(g_trackerMutex);
						const auto       prevIt = g_trackedActors.find(actorID);
						const bool       bodySurfaceChanged =
							(prevIt == g_trackedActors.end()) ||
							(prevIt->second.bodySurface.valid != res.bodySurface.valid) ||
							(prevIt->second.bodySurface.armorFingerprint != res.bodySurface.armorFingerprint) ||
							(std::abs(prevIt->second.bodySurface.torsoGrid.maxRadius - res.bodySurface.torsoGrid.maxRadius) > 0.15f);

						for (auto& grp : newSimGroups) {
							bool reused = false;
							if (prevIt != g_trackedActors.end()) {
								for (auto& oldGrp : prevIt->second.simGroups) {
									if (oldGrp.primaryShape.get() == grp.primaryShape.get() &&
									    oldGrp.primaryAsset && grp.primaryAsset &&
									    oldGrp.primaryAsset->cacheKey == grp.primaryAsset->cacheKey &&
									    oldGrp.solver.IsInitialized()) {
										grp.solver = std::move(oldGrp.solver);
										grp.tressFx = std::move(oldGrp.tressFx);
										grp.solverRests = oldGrp.solverRests;
										grp.lastStepFrame = oldGrp.lastStepFrame;
										if (bodySurfaceChanged) {
											grp.solver.UpdateBodyColliders(restColliders, collisionMargin);
										} else {
											grp.solver.Wake();
										}
										reused = true;
										break;
									}
								}
							}
							if (!reused) {
								grp.solver.Initialize(*grp.primaryAsset, restColliders, headWorld, collisionMargin);
								grp.solver.SetIdlePhase(static_cast<float>((actorID * 2654435761u) >> 8) / static_cast<float>(1u << 24));
							}
						}
					}

					if (isInteropFitted) {
						for (auto& grp : newSimGroups) {
							std::vector<Physics::FittedMesh>   strands;
							HeadgearInterop::CachedInteropPose pose;
							const auto fitShape = [&](RE::BSTriShape* a_shape, const Analysis::AnalyzedHairAsset& a_asset, const RE::BSTriShape* a_copyOf) {
								const auto verts = static_cast<std::uint32_t>(a_asset.bindings.size());
								const auto hasPose = [&](const RE::BSTriShape* a_of) {
									return a_of && HeadgearInterop::TryGetInteropPose(actorID, a_of, pose) && pose.vertexCount == verts;
								};
								if (!hasPose(a_shape) && !hasPose(a_copyOf)) {
									HeadgearInterop::SendInteropRelease(actorID, a_shape);
									return;
								}
								MeshUpdater::SetInteropOverride(
									actorID,
									a_shape,
									pose.fittedHeadPositions,
									pose.fittedSkinPositions,
									pose.interiorPinWeights,
									pose.isHoodMode);
								HeadgearInterop::SendInteropClaim(actorID, a_shape, verts);
								if (!FollowsOtherMesh(a_asset)) {
									auto& strand = strands.emplace_back(&a_asset);
									(void)MeshUpdater::TryGetRestHeadPositions(actorID, a_shape, strand.origHeadVerts);
									strand.fittedHeadVerts = pose.fittedHeadPositions;
									strand.headgearPins = pose.interiorPinWeights;
								}
							};
							fitShape(grp.primaryShape.get(), *grp.primaryAsset, nullptr);
							for (const auto& comp : grp.companions) {
								fitShape(comp.shape.get(), *comp.asset, comp.copyOf);
							}
							if (strands.empty()) {
								grp.solver.ClearHeadgearOverride(restColliders);
							} else {
								grp.solver.SetHeadgearOverride(
									Physics::BuildHeadgearOverrideFromPose(
										strands,
										pose.isHoodMode,
										pose.hasHelmetShell,
										pose.helmetShell,
										pose.helmetRimMinZ),
									restColliders);
							}
						}
						for (const auto* sk : skippedShapes) {
							HeadgearInterop::SendInteropRelease(actorID, sk);
						}
					} else if (isDhhFitted) {
						bool          yieldingNow = false;
						std::uint32_t escalation = 0;
						{
							std::scoped_lock lock(g_companionMutex);
							yieldingNow = g_companion.yielding;
							escalation = g_companion.escalation;
						}
						if (newUnconfirmedCapture) {
							companionYieldReason = "NewHairUnderDhhFit";
						} else if (!yieldingNow) {
							// While DHP waits for DHH nothing is written; the fit is taken when it hands back.
							const bool preferStored = !g_companionAdopting.load(std::memory_order_acquire);
							const auto stats = CompanionApplyFit(actorID, dhhFit, newSimGroups, restColliders, preferStored, escalation);
							if (stats.needYield) {
								companionYieldReason = "DhhFitMissing";
							}
							std::scoped_lock lock(g_companionMutex);
							auto&            d = g_companion.diag;
							d.headgear = res.headgearStatus.activeHeadgearName;
							d.hoodMode = dhhFit.hoodMode;
							d.pristineTrusted = stats.allTrusted;
							d.fitShapes = stats.shapes;
							d.fitVerts = stats.verts;
							d.pinnedVerts = stats.pinned;
							d.dhhPlacedVerts = stats.dhhPlaced;
							d.pinEscalation = escalation;
							logs::info(
								"[DhhCompanion] Following DHH fit of '{}' ({}, {} helmet tris, origin {}): {} shape(s), {}/{} verts held, {} placed by DHH, {} cutout-tucked, {} smoothed, rest pose {}{}",
								d.headgear,
								dhhFit.hoodMode ? "Hood Mode" : "Open Helmet",
								dhhFit.triangleCount,
								dhhFit.originFromHead ? "from face mesh" : "from helmet bounds",
								stats.shapes,
								stats.pinned,
								stats.verts,
								stats.dhhPlaced,
								stats.cutoutTucked,
								stats.smoothed,
								stats.allTrusted ? "confirmed" : "unconfirmed (contact-only pins)",
								escalation > 0 ? std::format(", hold level {}", escalation) : std::string{});
						}
					} else {
						for (auto& grp : newSimGroups) {
							grp.solver.ClearHeadgearOverride(restColliders);
						}
					}
				}
				WearStrands(actorID, isPlayer, res, meshes, parts, newSimGroups);
			} else {
				MeshUpdater::ClearInteropOverride(actorID);
				if (res.headgearStatus.policy != HeadgearInterop::HeadgearPolicy::kDeferredToLegacyDHH &&
				    HeadgearInterop::GetDhhStatus() == HeadgearInterop::DhhStatus::kInteropActive) {
					HeadgearInterop::SendInteropRelease(actorID, nullptr);
				}
				if (res.headgearStatus.policy != HeadgearInterop::HeadgearPolicy::kInteropFitted) {
					MeshUpdater::RestoreActorHair(actorID);
				}
			}

			if (!isPlayer && res.candidateShapes.empty()) {
				CleanupActorState(actorID, "InspectActorNow:NoCandidates");
			} else {
				std::scoped_lock lock(g_trackerMutex);
				auto&            rec = g_trackedActors[actorID];
				rec.policy = res.headgearStatus.policy;
				rec.bones = res.bones;
				rec.headEllipsoid = res.headEllipsoid;
				rec.bodySurface = res.bodySurface;
				rec.candidateShapeCount = res.candidateShapes.size();
				rec.analyzedShapes = std::move(analyzedMap);
				rec.simGroups = std::move(newSimGroups);
				rec.canManageHair = canManageHair;
			}

			if (isPlayer) {
				std::scoped_lock lock(g_diagMutex);
				g_playerDiagSnapshot.hasPlayerSnapshot = true;
				g_playerDiagSnapshot.playerHeadgearPolicy = HeadgearInterop::PolicyToString(res.headgearStatus.policy);
				g_playerDiagSnapshot.playerActiveHeadgear = res.headgearStatus.activeHeadgearName;
				g_playerDiagSnapshot.hasHeadEllipsoid = res.headEllipsoid.valid;
				g_playerDiagSnapshot.headCenter = res.headEllipsoid.center;
				g_playerDiagSnapshot.headRadii = res.headEllipsoid.radii;
				g_playerDiagSnapshot.playerShapes.clear();
				g_playerDiagSnapshot.playerShapes.reserve(res.allShapeReports.size());

				std::unordered_map<std::string, std::shared_ptr<const Analysis::AnalyzedHairAsset>> byName;
				for (const auto& al : analysisLogs) {
					byName.emplace(al.shapeName, al.asset);
				}

				for (const auto& s : res.allShapeReports) {
					DiagnosticShapeInfo info;
					info.name = s.shapeName;
					info.vertexCount = s.vertexCount;
					info.triangleCount = s.triangleCount;
					info.isMultiBone = s.isMultiBone;
					info.boneCount = s.boneCount;
					info.nonHeadWeightedVerts = s.nonHeadWeightedVerts;
					info.weightSource = HairDiscovery::WeightSourceToString(s.weightSource);
					info.roughHangDepth = s.roughHangDepth;
					info.isLikelyHairline = s.isLikelyHairlineCompanion;
					info.skipReason = s.skipReason;
					if (const auto it = byName.find(s.shapeName); it != byName.end() && it->second) {
						const auto& a = it->second;
						info.hasAnalysis = true;
						info.regime = a->regime;
						info.chainCount = static_cast<std::uint32_t>(a->chains.size());
						std::uint32_t nodes = 0;
						for (const auto& c : a->chains) {
							nodes += static_cast<std::uint32_t>(c.restNodes.size());
						}
						info.nodeCount = nodes;
						info.activeVertCount = static_cast<std::uint32_t>(a->activeVertexIndices.size());
						info.tornEdgeCount = a->tornEdgeCount;
						info.analysisTimeMs = a->analysisTimeMs;
						info.analysisSummary = a->summaryReason;
					}
					g_playerDiagSnapshot.playerShapes.push_back(std::move(info));
				}
			}

			LogInspectionResult(res, a_reason);
			if (res.isPlayer || Settings::IsDebugLogging()) {
				for (const auto& al : analysisLogs) {
					if (!al.asset) {
						continue;
					}
					std::uint32_t totalNodes = 0;
					for (const auto& c : al.asset->chains) {
						totalNodes += static_cast<std::uint32_t>(c.restNodes.size());
					}
					logs::info(
						"  [Analysis] '{}' regime={} | chains={} nodes={} bundleLinks={} | activeVerts={}/{} | pieces={} cards={} folds={} curls={} ropes={} wisps={} | tornEdges={} maxJump={:.2f} | nonHeadVerts={} | cacheHit={} time={:.2f}ms | {}",
						al.shapeName,
						Analysis::RegimeToString(al.asset->regime),
						al.asset->chains.size(),
						totalNodes,
						al.asset->bundleLinks.size(),
						al.asset->activeVertexIndices.size(),
						al.asset->bindings.size(),
						al.asset->pieceCount,
						al.asset->cardCount,
						al.asset->foldCount,
						al.asset->curlCount,
						al.asset->ropeCount,
						al.asset->wispCount,
						al.asset->tornEdgeCount,
						al.asset->maxEdgeWeightJump,
						al.nonHeadWeightedVerts,
						al.cacheHit,
						al.asset->analysisTimeMs,
						al.asset->summaryReason);
				}
			}

			if (companionYieldReason) {
				CompanionBeginYield(actorID, companionYieldReason, false, kYieldMinWaitDhhChange, kYieldWaitForFitSeconds);
			}
		}

		void ScanNearbyNPCs(RE::PlayerCharacter* a_player)
		{
			if (!a_player || !Settings::IsEnabled() || !Settings::IsEnableNPCs()) {
				return;
			}
			auto* processLists = RE::ProcessLists::GetSingleton();
			if (!processLists) {
				return;
			}

			for (const auto& handle : processLists->highActorHandles) {
				auto  actorPtr = handle.get();
				auto* actor = actorPtr.get();
				if (!IsEligibleNPC(actor, a_player, true)) {
					continue;
				}
				const RE::FormID actorID = actor->GetFormID();
				{
					std::scoped_lock lock(g_trackerMutex);
					if (g_trackedActors.contains(actorID)) {
						continue;
					}
				}
				EnqueueNPCUpdate(actorID);
			}
		}

		// An NPC filter setting changed: release tracked NPCs that no longer pass it, look for ones that now do.
		void ReapplyNPCFilter(const char* a_reason)
		{
			auto* taskInterface = SKSE::GetTaskInterface();
			if (!taskInterface) {
				return;
			}
			taskInterface->AddTask([a_reason]() {
				auto* player = RE::PlayerCharacter::GetSingleton();
				if (!player) {
					return;
				}
				const RE::FormID        playerID = player->GetFormID();
				std::vector<RE::FormID> toRemove;
				{
					std::scoped_lock lock(g_trackerMutex);
					for (const auto& [id, _] : g_trackedActors) {
						if (id != playerID && !IsEligibleNPC(RE::TESForm::LookupByID<RE::Actor>(id), player, false)) {
							toRemove.push_back(id);
						}
					}
				}
				for (const auto id : toRemove) {
					CleanupActorState(id, a_reason);
				}
				if (Settings::IsEnabled() && Settings::IsEnableNPCs()) {
					g_lastNPCDiscoveryTime = {};
					ScanNearbyNPCs(player);
				}
			});
		}

		void SchedulePlayerRefresh(const char* a_reason, bool a_clearAll)
		{
			if (a_clearAll) {
				g_clearAllPending.store(true, std::memory_order_release);
			}
			if (g_playerRefreshPending.exchange(true, std::memory_order_acq_rel)) {
				return;
			}
			if (auto* taskInterface = SKSE::GetTaskInterface()) {
				taskInterface->AddTask([a_reason]() {
					g_playerRefreshPending.store(false, std::memory_order_release);
					auto* player = RE::PlayerCharacter::GetSingleton();
					if (g_clearAllPending.exchange(false, std::memory_order_acq_rel) && player) {
						// Re-read only the player's hair from scratch. NPC captures stay: wiping them while their
						// records stay tracked left every NPC simulating with nowhere to write (frozen hair).
						MeshUpdater::CleanupActor(player->GetFormID());
					}
					if (player) {
						InspectActorNow(player, a_reason);
					}
				});
			} else {
				g_playerRefreshPending.store(false, std::memory_order_release);
			}
		}

		REL::Relocation<void (*)(RE::BSFaceGenNiNode*, RE::NiCullingProcess&, std::int32_t)> g_origFaceGenOnVisible;
		REL::Relocation<void (*)(RE::PlayerCharacter*, float)>                              g_origPlayerUpdate;
		REL::Relocation<void (*)(RE::PlayerCharacter*, bool)>                               g_origPlayerOnItemEquipped;
		REL::Relocation<void (*)(RE::Character*, RE::NiAVObject*, bool)>                    g_origCharacterSet3D;
		REL::Relocation<void (*)(RE::Character*, bool)>                                     g_origCharacterOnItemEquipped;

		bool IsSimulationPaused(float a_delta)
		{
			auto* ui = RE::UI::GetSingleton();
			auto* main = RE::Main::GetSingleton();
			return (ui && (ui->GameIsPaused() || ui->IsMenuOpen(RE::RaceSexMenu::MENU_NAME))) ||
			       g_raceSexMenuOpen.load(std::memory_order_acquire) ||
			       (main && main->GetRuntimeData().freezeTime) ||
			       (a_delta <= 1e-6f);
		}

		Physics::SolverConfig BuildSolverConfig()
		{
			Physics::SolverConfig solverCfg;
			solverCfg.gravity = Settings::GetGravity();
			solverCfg.inertiaScale = Settings::GetInertiaScale();
			solverCfg.damping = Settings::GetDamping();
			solverCfg.stiffness = Settings::GetStiffness();
			solverCfg.shortHairStiffness = Settings::GetShortHairStiffness();
			solverCfg.shortHairMotion = Settings::GetShortHairMotion();
			solverCfg.bangMotion = Settings::GetBangMotion();
			solverCfg.idleMotion = Settings::GetIdleMotion();
			solverCfg.bundleStiffness = Settings::GetBundleStiffness();
			solverCfg.collisionMargin = Settings::GetCollisionMargin();
			solverCfg.backHairDistance = Settings::GetBackHairDistance();
			solverCfg.strands = static_cast<std::uint32_t>((std::max)(1, Settings::GetTressFxStrands()));
			solverCfg.maxSubsteps = static_cast<std::uint32_t>((std::max)(1, Settings::GetSolverSubsteps()));
			solverCfg.solverIterations = static_cast<std::uint32_t>((std::max)(1, Settings::GetSolverIterations()));
			solverCfg.sleepThreshold = Settings::GetSleepThreshold();
			solverCfg.enableCollisions = Settings::IsEnableCollisions();
			return solverCfg;
		}

		struct GroupStep
		{
			Physics::StepTelemetry         telemetry;
			std::optional<TressFx::Placed> placed;          // where strands have the hair
			bool                           guides{ true };  // whether the guides have a say in it

			[[nodiscard]] std::optional<MeshUpdater::PlacedVertices> Of(std::size_t a_mesh, const Analysis::AnalyzedHairAsset& a_asset) const
			{
				if (!placed || a_mesh >= placed->hair->moved.size()) {
					return std::nullopt;
				}
				return MeshUpdater::PlacedVertices{ placed->hair->moved[a_mesh], placed->places, a_asset.bindings.size(), placed->share };
			}
		};

		// a_seconds: of the game since this hair last moved, where a_dt stops at the longest step the solver takes.
		GroupStep StepGroup(
			SimulatedHairGroup&          a_grp,
			bool                         a_tressFx,
			const Physics::SolverConfig& a_cfg,
			float                        a_dt,
			float                        a_seconds,
			float                        a_distance,
			const Math::Transform&       a_headWorld,
			const Physics::ColliderSet&  a_colliders)
		{
			GroupStep out;
			if (!a_tressFx) {
				a_grp.tressFx.Stop();
			} else {
				out.placed = a_grp.tressFx.Step({ a_cfg, Settings::IsEnableShortHair(), a_seconds, a_distance });
			}
			if (out.placed && out.placed->share >= 1.0f) {
				out.guides = false;
				a_grp.solverRests = true;
				out.telemetry.activeChains = out.placed->hair->StrandCount();
				out.telemetry.activeNodes = static_cast<std::uint32_t>(out.placed->hair->spots.size());
				return out;
			}
			if (std::exchange(a_grp.solverRests, false)) {
				// It has not moved since the strands took over.
				a_grp.solver.ResetToRestPose(a_headWorld);
				a_grp.wasSleeping = false;
				ForgetUpload(a_grp);
			}
			out.telemetry = a_grp.solver.Step(a_dt, a_headWorld, a_colliders, a_cfg);
			out.telemetry.isSleeping = out.telemetry.isSleeping && !out.placed;
			return out;
		}

		// Whether hair that moved so little since it was last written can wait for the next frame.
		bool CanWait(
			SimulatedHairGroup&                           a_grp,
			const GroupStep&                              a_step,
			const std::vector<Physics::SegmentTransform>& a_segs,
			const Physics::ColliderSet&                   a_colliders)
		{
			if (a_grp.skippedUploads >= kMaxSkippedUploads) {
				return false;
			}
			const float strands = a_step.placed ? a_step.placed->change : 0.0f;
			const float others = a_step.guides ? PoseChangeSinceUpload(a_grp, a_segs, a_colliders) : TorsoChangeSinceUpload(a_grp, a_colliders);
			return (std::max)(strands, others) < kUploadSkipEpsilon && (!a_step.placed || !a_step.guides);
		}

		// Adds one player frame to the performance window; at the end of a window whose average is high, writes
		// one line with where the time went: at most once per kPerfLogIntervalSeconds for the same hair, and right
		// away for hair that has no line yet (a hair swap is when the cost is worth reading).
		void AccumulatePlayerPerf(double a_totalMs, double a_solverMs, double a_skinMs, bool a_relaxRan)
		{
			const auto now = std::chrono::steady_clock::now();
			if (g_perf.frames == 0) {
				g_perf.start = now;
			}
			++g_perf.frames;
			g_perf.totalMs += a_totalMs;
			g_perf.solverMs += a_solverMs;
			g_perf.skinMs += a_skinMs;
			if (a_relaxRan) {
				++g_perf.relaxFrames;
			}
			{
				std::scoped_lock lock(g_diagMutex);
				g_perf.npcMs += g_npcSimTimeMs;
			}
			if (std::chrono::duration<double>(now - g_perf.start).count() < kPerfWindowSeconds) {
				return;
			}
			const double f = static_cast<double>(g_perf.frames);
			const double avg = (g_perf.totalMs + g_perf.npcMs) / f;
			std::string  shapeNames;
			for (const auto& ps : g_perf.shapes) {
				shapeNames += ps.name;
				shapeNames += '|';
			}
			const bool due = g_perf.lastLog.time_since_epoch().count() == 0 ||
			                 std::chrono::duration<double>(now - g_perf.lastLog).count() >= kPerfLogIntervalSeconds ||
			                 shapeNames != g_perf.lastShapes;
			if (avg >= kPerfLogMinMs && due) {
				g_perf.lastLog = now;
				g_perf.lastShapes = shapeNames;
				std::string shapes;
				for (const auto& ps : g_perf.shapes) {
					if (!shapes.empty()) {
						shapes += "; ";
					}
					shapes += ps.mirrored
					              ? std::format("'{}' {} verts, copied from its primary", ps.name, ps.verts)
					              : std::format("'{}' {} verts ({} moving, {} rigid)", ps.name, ps.verts, ps.moving, ps.rigid);
				}
				logs::info(
					"[Perf] Hair {:.2f} ms/frame over {} frames: player {:.2f} (solver {:.2f}, skinning {:.2f} = moving {:.2f}, rigid {:.2f}, relax {:.2f} on {}% of frames, upload {:.2f}), NPCs {:.2f}{} | uploads {}%, unchanged skipped {}% | {}",
					avg,
					g_perf.frames,
					g_perf.totalMs / f,
					g_perf.solverMs / f,
					g_perf.skinMs / f,
					g_perf.activeMs / f,
					g_perf.rigidMs / f,
					g_perf.relaxMs / f,
					static_cast<int>(100.0 * g_perf.relaxFrames / f),
					g_perf.uploadMs / f,
					g_perf.npcMs / f,
					TressFx::IsActive() ? std::format(", and {:.2f} on the graphics card", TressFx::GraphicsTime()) : std::string{},
					static_cast<int>(100.0 * g_perf.uploads / f),
					static_cast<int>(100.0 * g_perf.skipped / f),
					shapes.empty() ? std::string("no player hair written") : shapes);
			}
			const auto  lastLog = g_perf.lastLog;
			std::string lastShapes = std::move(g_perf.lastShapes);
			g_perf = PerfWindow{};  // shapes too: the next window lists only the hair written in it
			g_perf.lastLog = lastLog;
			g_perf.lastShapes = std::move(lastShapes);
		}

		// NPC hair: same solver and upload as the player, without the DHH hand-off (NPCs under headgear are never
		// managed). Off-screen NPCs are not stepped; the rest share a per-frame time budget, round-robin.
		void StepNPCPhysics(RE::PlayerCharacter* a_player, float a_delta)
		{
			if (!a_player || !Settings::IsEnabled() || !Settings::IsEnableNPCs() || IsSimulationPaused(a_delta)) {
				return;
			}

			const RE::FormID            playerID = a_player->GetFormID();
			const float                 dt = std::clamp(a_delta, 0.0f, 0.05f);
			const Physics::SolverConfig solverCfg = BuildSolverConfig();
			const bool                  multiBoneComp = Settings::IsEnableMultiBoneComp();
			const bool                  tressFx = TressFx::IsActive();
			const std::uint64_t         frame = g_frameCounter.load(std::memory_order_relaxed);
			const auto                  start = std::chrono::steady_clock::now();
			const RE::NiPoint3          playerPos = a_player->GetPosition();

			static std::vector<RE::FormID>                order;
			static std::vector<Physics::SegmentTransform> segTransforms;
			static std::vector<std::uint32_t>             chainSegOffsets;
			static std::unordered_map<RE::FormID, std::chrono::steady_clock::time_point> s_recaptureAt;
			if (s_recaptureAt.size() > 256) {
				s_recaptureAt.clear();
			}
			std::vector<RE::FormID>                       reinspect;
			std::uint32_t                                 tracked = 0;
			std::uint32_t                                 simulated = 0;

			{
				std::scoped_lock lock(g_trackerMutex);
				order.clear();
				for (auto& [id, rec] : g_trackedActors) {
					if (id != playerID) {
						++tracked;
						if (rec.canManageHair && !rec.simGroups.empty()) {
							order.push_back(id);
							rec.npcPendingDt = (std::min)(rec.npcPendingDt + dt, 0.25f);
						}
					}
				}
				std::sort(order.begin(), order.end());

				const std::size_t count = order.size();
				const std::size_t first = count ? (g_npcStepCursor % count) : 0;
				std::size_t       visited = 0;
				for (; visited < count; ++visited) {
					if (visited > 0 &&
					    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count() >= kNPCStepBudgetMs) {
						break;
					}
					const RE::FormID npcID = order[(first + visited) % count];
					if (IsNPCHeld(npcID)) {
						continue;
					}
					const auto visibility = MeshUpdater::GetActorVisibility(npcID, frame, kNPCVisibleWindowFrames);
					if (visibility == MeshUpdater::ActorVisibility::kNoMeshState) {
						// Capture was dropped: read the hair again (retried at most every kNPCRecaptureRetrySeconds,
						// in case it cannot be captured right now).
						auto& last = s_recaptureAt[npcID];
						if (last.time_since_epoch().count() == 0 ||
						    std::chrono::duration<double>(start - last).count() >= kNPCRecaptureRetrySeconds) {
							last = start;
							reinspect.push_back(npcID);
						}
						continue;
					}
					if (visibility == MeshUpdater::ActorVisibility::kHidden) {
						continue;
					}
					const auto it = g_trackedActors.find(npcID);
					if (it == g_trackedActors.end()) {
						continue;
					}
					auto&      rec = it->second;
					const auto* headObj = rec.bones.bones[static_cast<std::size_t>(HairDiscovery::CollisionBoneId::kHead)].get();
					if (!headObj) {
						reinspect.push_back(npcID);
						continue;
					}
					// Game time since this NPC last ran (more than one frame when the budget skipped it).
					const float sinceLast = (std::max)(rec.npcPendingDt, dt);
					const float stepDt = std::clamp(rec.npcPendingDt, dt, 0.05f);
					rec.npcPendingDt = 0.0f;

					Math::Transform            headWorld{};
					const Physics::ColliderSet colliders = ColliderRig::BuildHeadSpaceColliders(
						rec.headEllipsoid,
						rec.bones,
						&headWorld,
						&rec.bodySurface);
					const RE::NiTransform invHeadWorld = headObj->world.Invert();
					bool                  needsRefresh = false;

					// Idle sway fades out between kNPCIdleFullDistance and kNPCIdleZeroDistance: nobody sees it
					// there, and without it resting hair can go to sleep and cost nothing.
					Physics::SolverConfig npcCfg = solverCfg;
					const float           dist = (headObj->world.translate - playerPos).Length();
					{
						const float fade = 1.0f - std::clamp((dist - kNPCIdleFullDistance) / (kNPCIdleZeroDistance - kNPCIdleFullDistance), 0.0f, 1.0f);
						npcCfg.idleMotion = solverCfg.idleMotion * fade;
					}

					for (auto& grp : rec.simGroups) {
						if (!grp.primaryShape || !grp.primaryAsset || !grp.solver.IsInitialized()) {
							continue;
						}
						if (grp.lastStepFrame == 0 || frame - grp.lastStepFrame > kNPCResetAfterFrames) {
							grp.solver.ResetToRestPose(headWorld);
							grp.wasSleeping = false;
							ForgetUpload(grp);
						}
						grp.lastStepFrame = frame;
						const auto  step = StepGroup(grp, tressFx, npcCfg, stepDt, sinceLast, dist, headWorld, colliders);
						const auto& tel = step.telemetry;
						if (tel.isSleeping && grp.wasSleeping && !tel.teleportSnapped) {
							continue;
						}
						const bool settling = tel.isSleeping && !grp.wasSleeping;
						grp.wasSleeping = tel.isSleeping;
						if (step.guides) {
							grp.solver.ComputeSegmentTransforms(segTransforms, chainSegOffsets);
						}
						if (!tel.teleportSnapped && !settling && CanWait(grp, step, segTransforms, colliders)) {
							++grp.skippedUploads;
							continue;
						}

						const auto applyOne = [&](RE::BSTriShape* a_shape, const Analysis::AnalyzedHairAsset& a_asset, const RE::BSTriShape* a_mirrorFrom, std::size_t a_mesh) -> bool {
							if (!a_shape) {
								return false;
							}
							const auto placed = step.Of(a_mesh, a_asset);
							if (!placed && !step.guides) {
								return false;
							}
							MeshUpdater::ApplyResult ar;
							ar.mirrorUnsupported = true;
							if (a_mirrorFrom) {
								ar = MeshUpdater::MirrorSimulatedPose(npcID, a_mirrorFrom, a_shape, a_asset);
							}
							if (ar.mirrorUnsupported) {
								ar = MeshUpdater::ApplySimulatedPose(
									npcID,
									a_shape,
									a_asset,
									segTransforms,
									chainSegOffsets,
									invHeadWorld,
									colliders,
									solverCfg.enableCollisions,
									multiBoneComp,
									solverCfg.collisionMargin,
									placed ? &*placed : nullptr);
							}
							if (ar.pointerMismatch || ar.missingBackup) {
								needsRefresh = true;
							}
							return ar.wrote;
						};
						if (WriteHairGroup(grp, applyOne)) {
							RememberUpload(grp, segTransforms, colliders);
						}
					}
					++simulated;
					if (needsRefresh) {
						reinspect.push_back(npcID);
					}
				}
				g_npcStepCursor = count ? ((first + visited) % count) : 0;
			}

			for (const auto id : reinspect) {
				EnqueueNPCUpdate(id);
			}

			std::scoped_lock lock(g_diagMutex);
			g_npcTrackedCount = tracked;
			g_npcSimulatedCount = simulated;
			g_npcSimTimeMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();
		}

		void StepPlayerPhysics(RE::PlayerCharacter* a_player, float a_delta)
		{
			if (!a_player || !Settings::IsEnabled()) {
				return;
			}

			if (IsSimulationPaused(a_delta)) {
				std::scoped_lock lock(g_diagMutex);
				g_livePhysicsMetrics.status = "Paused";
				return;
			}

			const RE::FormID playerID = a_player->GetFormID();
			const float      dt = std::clamp(a_delta, 0.0f, 0.05f);

			const Physics::SolverConfig solverCfg = BuildSolverConfig();
			const bool                  multiBoneComp = Settings::IsEnableMultiBoneComp();
			const bool                  tressFx = TressFx::IsActive();

			const auto simStart = std::chrono::steady_clock::now();
			double     solverMs = 0.0;
			double     skinningMs = 0.0;

			LivePhysicsMetrics     metrics;
			bool                   needsRefresh = false;
			bool                   needsBodyRefresh = false;
			bool                   perfRelax = false;
			std::vector<PerfShape> perfShapes = std::move(g_perf.shapes);
			const bool         checkArmorFingerprint = ((g_frameCounter.load(std::memory_order_relaxed) % 15u) == 0u);
			const std::uint64_t liveArmorFP = checkArmorFingerprint ? HairDiscovery::ComputeBodyArmorFingerprint(a_player) : 0u;

			// Companion mode: while Dynamic Helmet Hair works on the hair, keep simulating but write nothing.
			const bool companionBlocked = g_companionWritesBlocked.load(std::memory_order_acquire);
			bool       companionHood = false;
			if (!companionBlocked) {
				std::scoped_lock lock(g_companionMutex);
				companionHood = g_companion.diag.hoodMode;
			}

			{
				std::scoped_lock lock(g_trackerMutex);
				const auto       it = g_trackedActors.find(playerID);
				if (it == g_trackedActors.end() || !it->second.canManageHair || it->second.simGroups.empty()) {
					metrics.status = Settings::IsEnablePlayer() ? "Inactive" : "Off for the player";
				} else {
					auto&                  rec = it->second;
					if (checkArmorFingerprint && liveArmorFP != 0u && liveArmorFP != rec.bodySurface.armorFingerprint) {
						needsBodyRefresh = true;
					}
					Math::Transform            headWorld{};
					const Physics::ColliderSet colliders = ColliderRig::BuildHeadSpaceColliders(
						rec.headEllipsoid,
						rec.bones,
						&headWorld,
						&rec.bodySurface);
					const auto*            headObj = rec.bones.bones[static_cast<std::size_t>(HairDiscovery::CollisionBoneId::kHead)].get();
					const RE::NiTransform  invHeadWorld = headObj ? headObj->world.Invert() : RE::NiTransform{};

					std::vector<Physics::SegmentTransform> segTransforms;
					std::vector<std::uint32_t>             chainSegOffsets;
					bool                                   allSleeping = true;
					// In first person no one sees the hair, and the graphics card has better things to do.
					const bool unseen = tressFx && MeshUpdater::GetActorVisibility(playerID, g_frameCounter.load(std::memory_order_relaxed), kNPCVisibleWindowFrames) == MeshUpdater::ActorVisibility::kHidden;

					for (auto& grp : rec.simGroups) {
						if (!grp.primaryShape || !grp.primaryAsset || !grp.solver.IsInitialized()) {
							continue;
						}
						if (unseen && grp.solverRests) {
							continue;
						}
						const auto tSolve0 = std::chrono::steady_clock::now();
						const auto  step = StepGroup(grp, tressFx, solverCfg, dt, std::clamp(a_delta, dt, 0.25f), 0.0f, headWorld, colliders);
						const auto& tel = step.telemetry;
						const auto  tSolve1 = std::chrono::steady_clock::now();
						solverMs += std::chrono::duration<double, std::milli>(tSolve1 - tSolve0).count();

						++metrics.hairGroups;
						metrics.tressFxGroups += step.placed ? 1u : 0u;
						metrics.tressFxStrands += step.placed ? step.placed->hair->StrandCount() : 0u;
						metrics.activeChains += tel.activeChains;
						metrics.activeNodes += tel.activeNodes;
						metrics.activeColliders = (std::max)(metrics.activeColliders, tel.activeColliders);
						metrics.collisionHits += tel.collisionHits;
						metrics.headLinearSpeed = (std::max)(metrics.headLinearSpeed, tel.headLinearSpeed);
						metrics.headAngularSpeedDeg = (std::max)(metrics.headAngularSpeedDeg, tel.headAngularSpeedDeg);
						metrics.maxTipDisplacement = (std::max)(metrics.maxTipDisplacement, tel.maxTipDisplacement);

						if (!tel.isSleeping) {
							allSleeping = false;
						}

						// Upload on active frames or on the transition frame into sleep
						if (companionBlocked) {
							// Not uploading: the next upload after the hand-back must happen even if asleep.
							grp.wasSleeping = false;
							ForgetUpload(grp);
							continue;
						}
						bool uploadThisFrame = !tel.isSleeping || !grp.wasSleeping || tel.teleportSnapped;
						if (uploadThisFrame) {
							if (step.guides) {
								grp.solver.ComputeSegmentTransforms(segTransforms, chainSegOffsets);
							}
							const bool settling = tel.isSleeping && !grp.wasSleeping;
							if (!tel.teleportSnapped && !settling && CanWait(grp, step, segTransforms, colliders)) {
								++grp.skippedUploads;
								++g_perf.skipped;
								uploadThisFrame = false;
							}
						}
						if (uploadThisFrame) {
							const auto tSkin0 = std::chrono::steady_clock::now();

							const auto applyOne = [&](RE::BSTriShape* a_shape, const Analysis::AnalyzedHairAsset& a_asset, const RE::BSTriShape* a_mirrorFrom, std::size_t a_mesh) -> bool {
								if (!a_shape) {
									return false;
								}
								const auto placed = step.Of(a_mesh, a_asset);
								if (!placed && !step.guides) {
									return false;
								}
								MeshUpdater::ApplyResult ar;
								ar.mirrorUnsupported = true;
								if (a_mirrorFrom) {
									ar = MeshUpdater::MirrorSimulatedPose(playerID, a_mirrorFrom, a_shape, a_asset);
								}
								if (ar.mirrorUnsupported) {
									ar = MeshUpdater::ApplySimulatedPose(
										playerID,
										a_shape,
										a_asset,
										segTransforms,
										chainSegOffsets,
										invHeadWorld,
										colliders,
										solverCfg.enableCollisions,
										multiBoneComp,
										solverCfg.collisionMargin,
										placed ? &*placed : nullptr);
								}
								if (ar.pointerMismatch || ar.missingBackup) {
									needsRefresh = true;
								}
								if (ar.wrote) {
									g_perf.activeMs += ar.activeMs;
									g_perf.rigidMs += ar.rigidMs;
									g_perf.relaxMs += ar.relaxMs;
									g_perf.uploadMs += ar.uploadMs;
									perfRelax = perfRelax || ar.relaxRan;
									const auto* key = static_cast<const void*>(a_shape);
									auto        ps = std::find_if(perfShapes.begin(), perfShapes.end(), [key](const PerfShape& a_p) { return a_p.shape == key; });
									if (ps == perfShapes.end()) {
										PerfShape fresh;
										fresh.shape = key;
										fresh.name = a_shape->name.c_str() ? a_shape->name.c_str() : "";
										perfShapes.push_back(std::move(fresh));
										ps = perfShapes.end() - 1;
									}
									ps->verts = static_cast<std::uint32_t>(a_asset.bindings.size());
									ps->moving = ar.activeVertsWritten;
									ps->rigid = ar.rigidVerts;
									ps->mirrored = ar.mirrored;
									metrics.activeVertices += ar.activeVertsWritten;
									if (ar.interopPinnedVerts > 0 || ar.interopSimulatedVerts > 0) {
										++metrics.interopFittedShapes;
										metrics.interopPinnedVerts += ar.interopPinnedVerts;
										metrics.interopSimulatedVerts += ar.interopSimulatedVerts;
									}
									if (ar.usedMultiBoneComp) {
										metrics.multiBoneCompActive = true;
									}
								}
								return ar.wrote;
							};

							if (WriteHairGroup(grp, applyOne)) {
								RememberUpload(grp, segTransforms, colliders);
								++g_perf.uploads;
							}
							const auto tSkin1 = std::chrono::steady_clock::now();
							skinningMs += std::chrono::duration<double, std::milli>(tSkin1 - tSkin0).count();
						} else {
							metrics.activeVertices += static_cast<std::uint32_t>(grp.primaryAsset->activeVertexIndices.size());
							for (const auto& comp : grp.companions) {
								if (comp.asset) {
									metrics.activeVertices += static_cast<std::uint32_t>(comp.asset->activeVertexIndices.size());
								}
							}
						}
						if (rec.policy == HeadgearInterop::HeadgearPolicy::kInteropFitted) {
							metrics.interopActive = true;
							HeadgearInterop::CachedInteropPose cp;
							if (HeadgearInterop::TryGetInteropPose(playerID, grp.primaryShape.get(), cp)) {
								metrics.interopMode = cp.isHoodMode ? "Hood Mode" : "Open Helmet";
							}
						} else if (rec.policy == HeadgearInterop::HeadgearPolicy::kDhhFitted) {
							metrics.interopActive = true;
							metrics.interopMode = companionHood ? "DHH Hood Mode" : "DHH Open Helmet";
						}
						grp.wasSleeping = tel.isSleeping;
					}

					metrics.isSleeping = allSleeping;
					metrics.status = companionBlocked ? "Waiting for Dynamic Helmet Hair" : (allSleeping ? "Sleeping" : "Simulating");
				}
			}

			metrics.solverTimeMs = solverMs;
			metrics.skinningTimeMs = skinningMs;
			metrics.totalSimTimeMs = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - simStart).count();

			g_perf.shapes = std::move(perfShapes);
			AccumulatePlayerPerf(metrics.totalSimTimeMs, solverMs, skinningMs, perfRelax);

			{
				std::scoped_lock lock(g_diagMutex);
				g_livePhysicsMetrics = std::move(metrics);
			}

			if (needsRefresh) {
				SchedulePlayerRefresh("DynamicDataPointerChanged", false);
			} else if (needsBodyRefresh) {
				SchedulePlayerRefresh("BodyArmor3DChanged", false);
			}
		}

		// The work DHP does once per game frame, after the player update: companion bookkeeping, player and NPC
		// hair physics, the NPC queue and upkeep. Main thread only: from the player update hook, or from the
		// fallback frame task while that update is stopped.
		void RunHairFrame(RE::PlayerCharacter* a_this, float a_delta)
		{
			if (!a_this || !Settings::IsEnabled()) {
				TressFx::RunFrame(true);  // lets go of what is left from before
				return;
			}
			// No time passed in while the world runs: take the engine's frame time (0 while the world is paused).
			if (a_delta <= 1e-6f) {
				a_delta = RE::GetSecondsSinceLastFrame();
			}

			g_frameCounter.fetch_add(1, std::memory_order_relaxed);
			if (const bool strands = StrandHairCompat::DrawsHairOf(a_this); g_playerHasStrands.exchange(strands, std::memory_order_acq_rel) != strands) {
				SchedulePlayerRefresh(strands ? "StrandHair:Strands" : "StrandHair:Mesh", false);
			}
			CompanionPostUpdate(a_this);
			StepPlayerPhysics(a_this, a_delta);
			// Everyone's strands at once: that costs the graphics card little more than one head's.
			const bool paused = IsSimulationPaused(a_delta);
			if (!Settings::IsEnableNPCs()) {
				TressFx::RunFrame(paused);
				return;
			}

			const auto now = std::chrono::steady_clock::now();

			ReleaseExpiredNPCHolds();

			// 1. Frame-budgeted NPC queue drain
			for (std::size_t processed = 0; processed < kMaxNPCsPerFrame; ++processed) {
				const double elapsedMs = std::chrono::duration<double, std::milli>(
					std::chrono::steady_clock::now() - now).count();
				if (processed > 0 && elapsedMs >= kMaxNPCFrameBudgetMs) {
					break;
				}

				RE::FormID nextNPC = 0;
				{
					std::scoped_lock lock(g_npcQueueMutex);
					if (g_npcPendingQueue.empty()) {
						break;
					}
					nextNPC = g_npcPendingQueue.front();
					g_npcPendingQueue.pop_front();
					g_npcPendingSet.erase(nextNPC);
				}

				if (IsNPCHeld(nextNPC)) {
					continue;  // re-queued when the hold ends
				}
				auto* actor = RE::TESForm::LookupByID<RE::Actor>(nextNPC);
				if (IsEligibleNPC(actor, a_this, true)) {
					InspectActorNow(actor, "NPCQueue");
				} else {
					CleanupActorState(nextNPC, "NPCQueue:Ineligible");
				}
			}

			// 2. Periodic tracked-NPC maintenance (500 ms)
			if (g_lastNPCMaintenanceTime.time_since_epoch().count() == 0 ||
			    std::chrono::duration<double, std::milli>(now - g_lastNPCMaintenanceTime).count() >= kNPCMaintenanceIntervalMs) {
				g_lastNPCMaintenanceTime = now;

				std::vector<RE::FormID> trackedNPCs;
				const RE::FormID        playerID = a_this->GetFormID();
				{
					std::scoped_lock lock(g_trackerMutex);
					for (const auto& [id, _] : g_trackedActors) {
						if (id != playerID) {
							trackedNPCs.push_back(id);
						}
					}
				}

				const float maxDist = Settings::GetMaxNPCDistance();
				const float hysteresisDist = (std::max)(maxDist * kNPCReleaseFactor, maxDist + kNPCReleaseMinMargin);
				const float hysteresisDistSq = hysteresisDist * hysteresisDist;

				for (const auto npcID : trackedNPCs) {
					auto* actor = RE::TESForm::LookupByID<RE::Actor>(npcID);
					if (!IsEligibleNPC(actor, a_this, false) ||
					    (actor->GetPosition() - a_this->GetPosition()).SqrLength() > hysteresisDistSq) {
						CleanupActorState(npcID, "NPCMaintenance:OutOfRangeOrInvalid");
					}
				}
			}

			// 3. Periodic nearby NPC discovery sweep (1500 ms)
			if (g_lastNPCDiscoveryTime.time_since_epoch().count() == 0 ||
			    std::chrono::duration<double, std::milli>(now - g_lastNPCDiscoveryTime).count() >= kNPCDiscoveryIntervalMs) {
				g_lastNPCDiscoveryTime = now;
				ScanNearbyNPCs(a_this);
			}

			// 4. NPC hair physics
			StepNPCPhysics(a_this, a_delta);
			TressFx::RunFrame(paused);
		}

		std::int64_t SteadyTicksNow() noexcept
		{
			return std::chrono::steady_clock::now().time_since_epoch().count();
		}

		// The player update hook has not run for kPlayerUpdateStallSeconds (and has run at least once).
		bool IsPlayerUpdateStalled() noexcept
		{
			const std::int64_t last = g_lastPlayerUpdateTicks.load(std::memory_order_acquire);
			if (last == 0) {
				return false;
			}
			const auto elapsed = std::chrono::steady_clock::duration(SteadyTicksNow() - last);
			return std::chrono::duration<double>(elapsed).count() >= kPlayerUpdateStallSeconds;
		}

		// A world that is not advancing has nothing to stand in for: menus, frozen time, no frame time.
		bool IsWorldStopped()
		{
			return IsSimulationPaused(RE::GetSecondsSinceLastFrame());
		}

		void RunFallbackFrame()
		{
			if (!Settings::IsEnabled() || !IsPlayerUpdateStalled() || IsWorldStopped()) {
				g_fallbackStallStreak = 0;
				return;
			}
			if (++g_fallbackStallStreak < kFallbackEngageFrames) {
				return;
			}
			auto* player = RE::PlayerCharacter::GetSingleton();
			if (!player) {
				return;
			}
			if (!g_fallbackDriving) {
				g_fallbackDriving = true;
				g_fallbackFrames = 0;
				g_fallbackSince = std::chrono::steady_clock::now();
				logs::info(
					"[Frame] The game's player update stopped while actors are still drawn (scene mods such as OStim do this for the length of a scene); hair physics runs from a frame task until it is back");
			}
			++g_fallbackFrames;
			MeshUpdater::OnMainThreadFrame();
			CompanionPreUpdate(player);
			RunHairFrame(player, RE::GetSecondsSinceLastFrame());
		}

		// From the face render hook (any thread): while the player update is stalled, queue one fallback frame.
		// At most one is queued, so it runs once per game frame.
		void RequestFallbackFrame()
		{
			if (!IsPlayerUpdateStalled() || g_fallbackFramePending.exchange(true, std::memory_order_acq_rel)) {
				return;
			}
			auto* taskInterface = SKSE::GetTaskInterface();
			if (!taskInterface) {
				g_fallbackFramePending.store(false, std::memory_order_release);
				return;
			}
			taskInterface->AddTask([]() {
				g_fallbackFramePending.store(false, std::memory_order_release);
				RunFallbackFrame();
			});
		}

		void Hook_FaceGenOnVisible(RE::BSFaceGenNiNode* a_this, RE::NiCullingProcess& a_process, std::int32_t a_alphaGroupIndex)
		{
			const bool enabled = a_this && Settings::IsEnabled();
			if (enabled) {
				RequestFallbackFrame();
				MeshUpdater::OnFaceNodeVisible(a_this, g_frameCounter.load(std::memory_order_relaxed));
			}
			g_origFaceGenOnVisible(a_this, a_process, a_alphaGroupIndex);
			if (enabled) {
				// DHH's re-apply runs inside this chain: what the hair holds now is what DHH wants rendered.
				MeshUpdater::OnFaceNodeRendered(a_this, g_frameCounter.load(std::memory_order_relaxed));
			}
		}

		void Hook_PlayerUpdate(RE::PlayerCharacter* a_this, float a_delta)
		{
			MeshUpdater::OnMainThreadFrame();
			if (a_this && Settings::IsEnabled()) {
				CompanionPreUpdate(a_this);
			}

			g_origPlayerUpdate(a_this, a_delta);

			g_lastPlayerUpdateTicks.store(SteadyTicksNow(), std::memory_order_release);
			g_fallbackStallStreak = 0;
			if (g_fallbackDriving) {
				g_fallbackDriving = false;
				logs::info(
					"[Frame] The game's player update is back after {:.1f}s; {} frames of hair physics ran from the frame task meanwhile",
					std::chrono::duration<double>(std::chrono::steady_clock::now() - g_fallbackSince).count(),
					g_fallbackFrames);
			}

			RunHairFrame(a_this, a_delta);
		}

		void Hook_PlayerOnItemEquipped(RE::PlayerCharacter* a_this, bool a_playAnim)
		{
			g_origPlayerOnItemEquipped(a_this, a_playAnim);
			if (a_this && Settings::IsEnabled()) {
				SchedulePlayerRefresh("Player:OnItemEquipped", false);
			}
		}

		void Hook_CharacterSet3D(RE::Character* a_this, RE::NiAVObject* a_object, bool a_queue3DTasks)
		{
			if (a_this && a_object == nullptr && !a_this->IsPlayerRef()) {
				CleanupActorState(a_this->GetFormID(), "Character::Set3D(null)");
			}

			g_origCharacterSet3D(a_this, a_object, a_queue3DTasks);

			if (a_this && a_object != nullptr && !a_this->IsPlayerRef() &&
			    Settings::IsEnabled() && Settings::IsEnableNPCs()) {
				EnqueueNPCUpdate(a_this->GetFormID());
			}
		}

		void Hook_CharacterOnItemEquipped(RE::Character* a_this, bool a_playAnim)
		{
			g_origCharacterOnItemEquipped(a_this, a_playAnim);
			if (a_this && !a_this->IsPlayerRef() &&
			    Settings::IsEnabled() && Settings::IsEnableNPCs()) {
				EnqueueNPCUpdate(a_this->GetFormID());
			}
		}

		void InstallHooks()
		{
			static std::atomic<bool> installed{ false };
			if (installed.exchange(true, std::memory_order_acq_rel)) {
				return;
			}

			const std::size_t faceGenOnVisibleSlot = REL::Relocate(0x34, 0x34, 0x35);
			const std::size_t playerUpdateSlot = REL::Relocate(0x0AD, 0x0AD, 0x0AF);
			const std::size_t onItemEquippedSlot = REL::Relocate(0x0B2, 0x0B2, 0x0B4);
			constexpr std::size_t characterSet3DSlot = 0x06C;

			REL::Relocation<std::uintptr_t> faceGenVtbl{ RE::BSFaceGenNiNode::VTABLE[0] };
			g_origFaceGenOnVisible = faceGenVtbl.write_vfunc(faceGenOnVisibleSlot, Hook_FaceGenOnVisible);

			REL::Relocation<std::uintptr_t> playerVtbl{ RE::PlayerCharacter::VTABLE[0] };
			g_origPlayerUpdate = playerVtbl.write_vfunc(playerUpdateSlot, Hook_PlayerUpdate);
			g_origPlayerOnItemEquipped = playerVtbl.write_vfunc(onItemEquippedSlot, Hook_PlayerOnItemEquipped);

			REL::Relocation<std::uintptr_t> characterVtbl{ RE::Character::VTABLE[0] };
			g_origCharacterSet3D = characterVtbl.write_vfunc(characterSet3DSlot, Hook_CharacterSet3D);
			g_origCharacterOnItemEquipped = characterVtbl.write_vfunc(onItemEquippedSlot, Hook_CharacterOnItemEquipped);

			logs::info(
				"[SimulationManager] Installed vtable hooks: BSFaceGenNiNode::OnVisible(0x{:X}), PlayerCharacter::Update(0x{:X}), PlayerCharacter::OnItemEquipped(0x{:X}), Character::Set3D(0x{:X}), Character::OnItemEquipped(0x{:X})",
				faceGenOnVisibleSlot,
				playerUpdateSlot,
				onItemEquippedSlot,
				characterSet3DSlot,
				onItemEquippedSlot);
		}
	}

	SimulationManager* SimulationManager::GetSingleton()
	{
		static SimulationManager singleton;
		return std::addressof(singleton);
	}

	void SimulationManager::Register()
	{
		InstallHooks();

		if (auto* holder = RE::ScriptEventSourceHolder::GetSingleton()) {
			holder->AddEventSink<RE::TESEquipEvent>(GetSingleton());
			holder->AddEventSink<RE::TESObjectLoadedEvent>(GetSingleton());
			holder->AddEventSink<RE::TESDeathEvent>(GetSingleton());
			logs::info("[SimulationManager] Registered TESEquipEvent, TESObjectLoadedEvent, TESDeathEvent sinks");
		}

		if (auto* niNodeSource = SKSE::GetNiNodeUpdateEventSource()) {
			niNodeSource->AddEventSink(GetSingleton());
			logs::info("[SimulationManager] Registered NiNodeUpdateEvent sink");
		}

		if (auto* ui = RE::UI::GetSingleton()) {
			ui->AddEventSink<RE::MenuOpenCloseEvent>(GetSingleton());
			logs::info("[SimulationManager] Registered MenuOpenCloseEvent sink");
		}
	}

	void SimulationManager::OnPostLoadGame()
	{
		ClearNPCQueue();
		{
			std::scoped_lock lock(g_trackerMutex);
			g_trackedActors.clear();
		}
		g_lastNPCMaintenanceTime = {};
		g_lastNPCDiscoveryTime = {};
		MeshUpdater::ClearAllBackups();
		HeadgearInterop::ClearAll();
		HairDiscovery::ClearRestFrameLocks();
		CompanionReset(false);

		if (Settings::IsEnabled()) {
			SchedulePlayerRefresh("kPostLoadGame", true);
		}
	}

	void SimulationManager::OnNewGame()
	{
		ClearNPCQueue();
		{
			std::scoped_lock lock(g_trackerMutex);
			g_trackedActors.clear();
		}
		g_lastNPCMaintenanceTime = {};
		g_lastNPCDiscoveryTime = {};
		MeshUpdater::ClearAllBackups();
		HeadgearInterop::ClearAll();
		HairDiscovery::ClearRestFrameLocks();
		CompanionReset(false);

		if (Settings::IsEnabled()) {
			SchedulePlayerRefresh("kNewGame", true);
		}
	}

	void SimulationManager::SetModEnabled(bool a_enabled)
	{
		Settings::SetEnabled(a_enabled);
		if (auto* taskInterface = SKSE::GetTaskInterface()) {
			taskInterface->AddTask([a_enabled]() {
				if (!a_enabled) {
					DisableAllOnMainThread();
					CompanionReset(true);
				} else if (auto* player = RE::PlayerCharacter::GetSingleton()) {
					if (HeadgearInterop::GetDhhStatus() == HeadgearInterop::DhhStatus::kInteropActive) {
						HeadgearInterop::SendPoseResendRequest(player->GetFormID());
					}
					InspectActorNow(player, "SetModEnabled:true");
					if (Settings::IsEnableNPCs()) {
						ScanNearbyNPCs(player);
					}
				}
			});
		}
	}

	void SimulationManager::SetEnablePlayer(bool a_enabled)
	{
		Settings::SetEnablePlayer(a_enabled);
		// Off: the refresh restores and releases the player's hair (InspectActorNow). On: it is read again.
		SchedulePlayerRefresh(a_enabled ? "SetEnablePlayer:true" : "SetEnablePlayer:false", false);
	}

	void SimulationManager::SetEnableFemaleNPCs(bool a_enabled)
	{
		Settings::SetEnableFemaleNPCs(a_enabled);
		ReapplyNPCFilter(a_enabled ? "FemaleNPCs:true" : "FemaleNPCs:false");
	}

	void SimulationManager::SetEnableMaleNPCs(bool a_enabled)
	{
		Settings::SetEnableMaleNPCs(a_enabled);
		ReapplyNPCFilter(a_enabled ? "MaleNPCs:true" : "MaleNPCs:false");
	}

	void SimulationManager::SetEnableNPCs(bool a_enabled)
	{
		Settings::SetEnableNPCs(a_enabled);
		if (auto* taskInterface = SKSE::GetTaskInterface()) {
			taskInterface->AddTask([a_enabled]() {
				auto*            player = RE::PlayerCharacter::GetSingleton();
				const RE::FormID playerID = player ? player->GetFormID() : 0x14;
				if (!a_enabled) {
					ClearNPCQueue();
					CleanupAllNPCs(playerID);
				} else if (Settings::IsEnabled() && player) {
					g_lastNPCDiscoveryTime = {};
					ScanNearbyNPCs(player);
				}
			});
		}
	}

	void SimulationManager::SetFollowersOnly(bool a_followersOnly)
	{
		Settings::SetFollowersOnly(a_followersOnly);
		if (auto* taskInterface = SKSE::GetTaskInterface()) {
			taskInterface->AddTask([a_followersOnly]() {
				auto*            player = RE::PlayerCharacter::GetSingleton();
				const RE::FormID playerID = player ? player->GetFormID() : 0x14;
				if (a_followersOnly) {
					ClearNPCQueue();
					std::vector<RE::FormID> toRemove;
					{
						std::scoped_lock lock(g_trackerMutex);
						for (const auto& [id, _] : g_trackedActors) {
							if (id == playerID) {
								continue;
							}
							auto* actor = RE::TESForm::LookupByID<RE::Actor>(id);
							if (!actor || !actor->IsPlayerTeammate()) {
								toRemove.push_back(id);
							}
						}
					}
					for (const auto id : toRemove) {
						CleanupActorState(id, "FollowersOnly:true");
					}
				} else if (Settings::IsEnabled() && Settings::IsEnableNPCs() && player) {
					g_lastNPCDiscoveryTime = {};
					ScanNearbyNPCs(player);
				}
			});
		}
	}

	bool SimulationManager::PlayerHasStrands() noexcept
	{
		return g_playerHasStrands.load(std::memory_order_acquire);
	}

	void SimulationManager::RequestFullRefresh(bool a_analysisSettingsChanged)
	{
		if (auto* taskInterface = SKSE::GetTaskInterface()) {
			taskInterface->AddTask([a_analysisSettingsChanged]() {
				if (a_analysisSettingsChanged) {
					// Hair in use keeps its analysis (shared ownership); the refresh below re-analyses it.
					g_analysisCache.Clear();
				}
				if (!Settings::IsEnabled()) {
					return;
				}
				auto* player = RE::PlayerCharacter::GetSingleton();
				if (player) {
					InspectActorNow(player, kMenuRefreshReason);
				}
				if (Settings::IsEnableNPCs() && player) {
					std::vector<RE::FormID> npcIDs;
					const RE::FormID        playerID = player->GetFormID();
					{
						std::scoped_lock lock(g_trackerMutex);
						for (const auto& [id, _] : g_trackedActors) {
							if (id != playerID) {
								npcIDs.push_back(id);
							}
						}
					}
					for (const auto id : npcIDs) {
						EnqueueNPCUpdate(id);
					}
					g_lastNPCDiscoveryTime = {};
					ScanNearbyNPCs(player);
				}
			});
		}
	}

	void SimulationManager::WakePlayerPhysics()
	{
		std::scoped_lock lock(g_trackerMutex);
		if (const auto it = g_trackedActors.find(0x14); it != g_trackedActors.end()) {
			for (auto& grp : it->second.simGroups) {
				grp.solver.Wake();
				grp.wasSleeping = false;
			}
		}
	}

	void SimulationManager::WakeAndResetPlayerPhysics()
	{
		if (auto* taskInterface = SKSE::GetTaskInterface()) {
			taskInterface->AddTask([]() {
				auto* player = RE::PlayerCharacter::GetSingleton();
				if (!player) {
					return;
				}
				const RE::FormID playerID = player->GetFormID();
				MeshUpdater::RestoreActorHair(playerID);
				std::scoped_lock lock(g_trackerMutex);
				if (const auto it = g_trackedActors.find(playerID); it != g_trackedActors.end()) {
					Math::Transform headWorld{};
					if (const auto* headObj = it->second.bones.bones[static_cast<std::size_t>(HairDiscovery::CollisionBoneId::kHead)].get()) {
						headWorld = Math::FromNi(headObj->world);
					}
					for (auto& grp : it->second.simGroups) {
						grp.solver.ResetToRestPose(headWorld);
						grp.solverRests = false;
						grp.tressFx.Restart();
						grp.wasSleeping = false;
						ForgetUpload(grp);
					}
				}
			});
		}
	}

	void SimulationManager::OnInteropPoseUpdated(RE::FormID a_actorID)
	{
		if (!Settings::IsEnabled() || a_actorID == 0) {
			return;
		}
		if (a_actorID == 0x14) {
			SchedulePlayerRefresh("DHH:InteropPoseUpdate", false);
		} else if (Settings::IsEnableNPCs()) {
			EnqueueNPCUpdate(a_actorID);
		}
	}

	void SimulationManager::OnInteropPoseCleared(RE::FormID a_actorID)
	{
		if (a_actorID == 0) {
			return;
		}
		MeshUpdater::ClearInteropOverride(a_actorID);
		if (!Settings::IsEnabled()) {
			return;
		}
		if (a_actorID == 0x14) {
			SchedulePlayerRefresh("DHH:InteropPoseCleared", false);
		} else if (Settings::IsEnableNPCs()) {
			EnqueueNPCUpdate(a_actorID);
		}
	}

	void SimulationManager::DumpDiagnosticsToLog()
	{
		if (auto* taskInterface = SKSE::GetTaskInterface()) {
			taskInterface->AddTask([]() {
				if (auto* player = RE::PlayerCharacter::GetSingleton()) {
					InspectActorNow(player, "ManualDump");
				}
			});
		}
	}

	DiagnosticSnapshot SimulationManager::GetPlayerDiagnosticSnapshot()
	{
		DiagnosticSnapshot snap;
		{
			std::scoped_lock lock(g_diagMutex);
			snap = g_playerDiagSnapshot;
			snap.livePhysics = g_livePhysicsMetrics;
			snap.livePhysics.npcTracked = g_npcTrackedCount;
			snap.livePhysics.npcSimulated = g_npcSimulatedCount;
			snap.livePhysics.npcSimTimeMs = g_npcSimTimeMs;
		}
		const auto meshStats = MeshUpdater::GetTrackedFaceNodeStats();
		const auto cacheStats = g_analysisCache.GetStats();
		snap.trackedActorCount = meshStats.trackedActors;
		snap.trackedShapeCount = meshStats.trackedShapes;
		snap.visibleCallbacks = meshStats.totalVisibleCallbacks;
		snap.livePhysics.overwriteGuards = meshStats.totalOverwriteGuards;
		snap.cacheEntries = cacheStats.entries;
		snap.cacheHits = cacheStats.hits;
		snap.cacheMisses = cacheStats.misses;
		{
			std::scoped_lock lock(g_companionMutex);
			snap.dhhCompanion = g_companion.diag;
			snap.dhhCompanion.active = g_companion.enabled;
		}
		return snap;
	}

	RE::BSEventNotifyControl SimulationManager::ProcessEvent(
		const RE::TESEquipEvent* a_event,
		RE::BSTEventSource<RE::TESEquipEvent>*)
	{
		if (!Settings::IsEnabled() || !a_event || !a_event->actor) {
			return RE::BSEventNotifyControl::kContinue;
		}
		auto* actor = a_event->actor->As<RE::Actor>();
		if (!actor) {
			return RE::BSEventNotifyControl::kContinue;
		}
		if (actor->IsPlayerRef()) {
			// Companion mode: DHH reacts to head-slot equips with a queued task that captures the hair as it is
			// then. Put DHP's rest pose back and stop writing now, before that task runs.
			if (IsCompanionEnabled()) {
				auto* form = RE::TESForm::LookupByID(a_event->baseObject);
				if (DhhCompat::IsHeadgearRelevantForm(form, actor->GetRace())) {
					const auto view = DhhCompat::EvaluateActor(actor);
					if (view.state != DhhCompat::DhhState::kNotHandled) {
						CompanionBeginYield(
							actor->GetFormID(),
							a_event->equipped ? "HeadgearEquipped" : "HeadgearUnequipped",
							true,
							kYieldMinWaitDhhChange,
							(a_event->equipped && view.state == DhhCompat::DhhState::kFitted) ? kYieldWaitForFitSeconds : 0.0);
					}
				}
			}
			SchedulePlayerRefresh("TESEquipEvent", false);
		} else if (Settings::IsEnableNPCs() && !actor->IsDead()) {
			const RE::FormID npcID = actor->GetFormID();
			if (HeadgearInterop::IsDhhCompanionMode()) {
				auto* form = RE::TESForm::LookupByID(a_event->baseObject);
				if (DhhCompat::IsHeadgearRelevantForm(form, actor->GetRace())) {
					// DHH captures the hair on a queued task after a head-slot change: give it the rest pose,
					// not a physics frame, and stay off the hair until its fit (or restore) has landed.
					HoldNPC(npcID, kNPCHeadgearHoldSeconds);
					MeshUpdater::RestoreActorHair(npcID);
				}
			}
			EnqueueNPCUpdate(npcID);
		}
		return RE::BSEventNotifyControl::kContinue;
	}

	RE::BSEventNotifyControl SimulationManager::ProcessEvent(
		const SKSE::NiNodeUpdateEvent* a_event,
		RE::BSTEventSource<SKSE::NiNodeUpdateEvent>*)
	{
		if (!Settings::IsEnabled() || !a_event || !a_event->reference) {
			return RE::BSEventNotifyControl::kContinue;
		}
		if (a_event->reference->IsPlayerRef()) {
			SchedulePlayerRefresh("NiNodeUpdateEvent", false);
		} else if (Settings::IsEnableNPCs()) {
			if (auto* actor = a_event->reference->As<RE::Actor>(); actor && !actor->IsDead()) {
				EnqueueNPCUpdate(actor->GetFormID());
			}
		}
		return RE::BSEventNotifyControl::kContinue;
	}

	RE::BSEventNotifyControl SimulationManager::ProcessEvent(
		const RE::MenuOpenCloseEvent* a_event,
		RE::BSTEventSource<RE::MenuOpenCloseEvent>*)
	{
		if (!Settings::IsEnabled() || !a_event) {
			return RE::BSEventNotifyControl::kContinue;
		}
		if (a_event->menuName == RE::RaceSexMenu::MENU_NAME) {
			if (a_event->opening) {
				g_raceSexMenuOpen.store(true, std::memory_order_release);
				if (auto* taskInterface = SKSE::GetTaskInterface()) {
					taskInterface->AddTask([]() {
						MeshUpdater::RestoreActorHair(0x14);
						HeadgearInterop::SendInteropRelease(0x14, nullptr);
					});
				}
			} else {
				g_raceSexMenuOpen.store(false, std::memory_order_release);
				{
					const double     now = NowSeconds();
					std::scoped_lock lock(g_companionMutex);
					if (g_companion.yielding) {
						g_companion.yieldFirstStart = now;
						g_companion.settle.Begin(now);
					}
				}
				if (auto* taskInterface = SKSE::GetTaskInterface()) {
					taskInterface->AddTask([]() {
						if (HeadgearInterop::GetDhhStatus() == HeadgearInterop::DhhStatus::kInteropActive) {
							HeadgearInterop::SendPoseResendRequest(0x14);
						}
					});
				}
				SchedulePlayerRefresh("RaceSexMenu:Close", true);
			}
		}
		return RE::BSEventNotifyControl::kContinue;
	}

	RE::BSEventNotifyControl SimulationManager::ProcessEvent(
		const RE::TESObjectLoadedEvent* a_event,
		RE::BSTEventSource<RE::TESObjectLoadedEvent>*)
	{
		if (!a_event || a_event->formID == 0 || a_event->formID == 0x14) {
			return RE::BSEventNotifyControl::kContinue;
		}
		const RE::FormID formID = a_event->formID;
		if (!a_event->loaded) {
			if (auto* taskInterface = SKSE::GetTaskInterface()) {
				taskInterface->AddTask([formID]() {
					CleanupActorState(formID, "TESObjectLoaded:Unload");
				});
			}
			return RE::BSEventNotifyControl::kContinue;
		}
		if (Settings::IsEnabled() && Settings::IsEnableNPCs()) {
			if (auto* actor = RE::TESForm::LookupByID<RE::Actor>(formID);
			    actor && !actor->IsPlayerRef() && !actor->IsDead()) {
				EnqueueNPCUpdate(formID);
			}
		}
		return RE::BSEventNotifyControl::kContinue;
	}

	RE::BSEventNotifyControl SimulationManager::ProcessEvent(
		const RE::TESDeathEvent* a_event,
		RE::BSTEventSource<RE::TESDeathEvent>*)
	{
		if (!a_event || !a_event->actorDying || a_event->actorDying->IsPlayerRef()) {
			return RE::BSEventNotifyControl::kContinue;
		}
		const RE::FormID actorID = a_event->actorDying->GetFormID();
		if (actorID != 0) {
			if (auto* taskInterface = SKSE::GetTaskInterface()) {
				taskInterface->AddTask([actorID]() {
					CleanupActorState(actorID, "TESDeathEvent");
				});
			}
		}
		return RE::BSEventNotifyControl::kContinue;
	}
}
