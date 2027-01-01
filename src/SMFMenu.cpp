#include "SMFMenu.h"

#include "HairDiscovery.h"
#include "HeadgearInterop.h"
#include "Settings.h"
#include "SimulationManager.h"
#include "StrandHairCompat.h"
#include "TressFxMode.h"

#ifndef _SILENCE_CXX17_CODECVT_HEADER_DEPRECATION_WARNING
#define _SILENCE_CXX17_CODECVT_HEADER_DEPRECATION_WARNING
#endif
#include "SKSEMenuFramework.h"

#include <array>
#include <chrono>
#include <cstdio>

namespace DynamicHairPhysics::SMFMenu
{
	namespace
	{
		bool                                  g_buffersInitialized = false;
		std::array<char, 512>                 g_excludeTokensBuf{};
		std::chrono::steady_clock::time_point g_saveFeedbackTime{};
		bool                                  g_saveFeedbackOk = false;
		bool                                  g_showSaveFeedback = false;

		void SyncBuffersFromSettings()
		{
			const auto excludeStr = Settings::GetExcludeHairTokensString();
			std::snprintf(g_excludeTokensBuf.data(), g_excludeTokensBuf.size(), "%s", excludeStr.c_str());
			g_buffersInitialized = true;
		}

		void HelpText(const char* a_text)
		{
			ImGuiMCP::TextDisabled("%s", a_text);
		}

		void __stdcall RenderSettings()
		{
			if (!g_buffersInitialized) {
				SyncBuffersFromSettings();
			}

			// --- General ---
			ImGuiMCP::SeparatorText("General");

			bool enabled = Settings::IsEnabled();
			if (ImGuiMCP::Checkbox("Enable Dynamic Hair Physics", &enabled)) {
				SimulationManager::SetModEnabled(enabled);
			}
			HelpText("Master switch for native runtime hair physics.");

			bool debugLog = Settings::IsDebugLogging();
			if (ImGuiMCP::Checkbox("Debug Logging", &debugLog)) {
				Settings::SetDebugLogging(debugLog);
			}
			HelpText("Writes detailed hair discovery and diagnostic traces to DynamicHairPhysics.log.");

			bool enablePlayer = Settings::IsEnablePlayer();
			if (ImGuiMCP::Checkbox("Enable for Player", &enablePlayer)) {
				SimulationManager::SetEnablePlayer(enablePlayer);
			}
			HelpText("Hair physics on your own character. Off leaves the player's hair to the game (and to Dynamic Helmet Hair, if installed).");

			bool enableNPCs = Settings::IsEnableNPCs();
			if (ImGuiMCP::Checkbox("Enable for NPCs", &enableNPCs)) {
				SimulationManager::SetEnableNPCs(enableNPCs);
			}
			HelpText("Enables runtime hair discovery and physics for nearby NPCs.");

			bool followersOnly = Settings::IsFollowersOnly();
			if (ImGuiMCP::Checkbox("Followers Only", &followersOnly)) {
				SimulationManager::SetFollowersOnly(followersOnly);
			}
			HelpText("Restricts NPC hair simulation to active followers/teammates.");

			bool femaleNPCs = Settings::IsEnableFemaleNPCs();
			if (ImGuiMCP::Checkbox("Female NPCs", &femaleNPCs)) {
				SimulationManager::SetEnableFemaleNPCs(femaleNPCs);
			}
			HelpText("Simulates the hair of female NPCs (followers included).");

			bool maleNPCs = Settings::IsEnableMaleNPCs();
			if (ImGuiMCP::Checkbox("Male NPCs", &maleNPCs)) {
				SimulationManager::SetEnableMaleNPCs(maleNPCs);
			}
			HelpText("Simulates the hair of male NPCs (followers included). Turn off to save frame time on male NPCs.");

			float maxDist = Settings::GetMaxNPCDistance();
			if (ImGuiMCP::SliderFloat("Max NPC Distance", &maxDist, 20.0f, 8192.0f, "%.0f", ImGuiMCP::ImGuiSliderFlags_Logarithmic)) {
				Settings::SetMaxNPCDistance(maxDist);
			}
			HelpText("Maximum distance from the player (in Skyrim units, about 70 = 1 meter) for NPC simulation. Lower it to save frame time.");

			int maxActors = Settings::GetMaxSimulatedActors();
			if (ImGuiMCP::SliderInt("Max Simulated Actors", &maxActors, 1, 64)) {
				Settings::SetMaxSimulatedActors(maxActors);
			}
			HelpText("Hard cap on simultaneously tracked/simulated actors.");

			ImGuiMCP::Spacing();

			// --- Hair Analysis ---
			ImGuiMCP::SeparatorText("Hair Analysis");

			bool analysisChanged = false;

			bool enableShort = Settings::IsEnableShortHair();
			if (ImGuiMCP::Checkbox("Enable Short/Medium Hair Physics", &enableShort)) {
				Settings::SetEnableShortHair(enableShort);
				analysisChanged = true;
			}
			HelpText("Applies gentle shape-preserving physics to short/medium hair above Min Hang Length.");

			// These sliders change how hair is analysed. Each new value means a full re-analysis (tens of ms on dense
			// hair), so the value follows the drag but the hair is re-analysed once, when the slider is released.
			float minHang = Settings::GetMinHangLength();
			if (ImGuiMCP::SliderFloat("Min Hang Length (Buzzcut Filter)", &minHang, 1.0f, 25.0f, "%.1f")) {
				Settings::SetMinHangLength(minHang);
			}
			if (ImGuiMCP::IsItemDeactivatedAfterEdit()) {
				analysisChanged = true;
			}
			HelpText("Styles shorter than this rough hang depth (units) stay static (default: 5.5).");

			float shortThresh = Settings::GetShortHairThreshold();
			if (ImGuiMCP::SliderFloat("Short Hair Threshold", &shortThresh, 10.0f, 60.0f, "%.1f")) {
				Settings::SetShortHairThreshold(shortThresh);
			}
			if (ImGuiMCP::IsItemDeactivatedAfterEdit()) {
				analysisChanged = true;
			}
			HelpText("Hang length below which hair uses Short Hair Stiffness (default: 30.0).");

			ImGuiMCP::InputText("Exclude Hair Tokens", g_excludeTokensBuf.data(), g_excludeTokensBuf.size());
			HelpText("Comma-separated case-insensitive substrings to exclude from physics.");
			if (ImGuiMCP::Button("Apply Exclusions")) {
				Settings::SetExcludeHairTokensString(g_excludeTokensBuf.data());
				analysisChanged = true;
			}

			if (analysisChanged) {
				SimulationManager::RequestFullRefresh(true);
			}

			ImGuiMCP::Spacing();

			// --- Physics (Phase 3 Solver Parameters) ---
			ImGuiMCP::SeparatorText("Physics (Solver Parameters)");

			bool physicsChanged = false;

			{
				using TressFx::Availability;
				constexpr const char* kModes[]{ "SMP like", "AMD TressFX" };
				const auto            availability = TressFx::GetAvailability();
				const bool            chosen = Settings::GetPhysicsMode() == Settings::PhysicsMode::kTressFx;
				int                   mode = chosen && availability == Availability::kAvailable ? 1 : 0;
				ImGuiMCP::BeginDisabled(availability != Availability::kAvailable);
				if (ImGuiMCP::Combo("Physics Mode", &mode, kModes, 2)) {
					Settings::SetPhysicsMode(mode == 1 ? Settings::PhysicsMode::kTressFx : Settings::PhysicsMode::kSmpLike);
					physicsChanged = true;
					SimulationManager::RequestFullRefresh();  // the hair is read again, for strands to be found in it
				}
				ImGuiMCP::EndDisabled();

				constexpr ImGuiMCP::ImVec4 kYellow{ 1.0f, 0.85f, 0.3f, 1.0f };
				switch (availability) {
				case Availability::kNoStrandHair:
					ImGuiMCP::TextColored(kYellow, "AMD TressFX needs the mod StrandHair - TressFX Hair Engine, which is not installed.");
					break;
				case Availability::kNoGraphics:
					ImGuiMCP::TextColored(kYellow, "AMD TressFX does not work on this graphics card (see DynamicHairPhysics.log).");
					break;
				case Availability::kAvailable:
					if (chosen) {
						const auto live = SimulationManager::GetPlayerDiagnosticSnapshot().livePhysics;
						if (live.hairGroups > 0 && live.tressFxGroups < live.hairGroups) {
							ImGuiMCP::TextColored(kYellow, "SMP like physics moves your hair until its TressFX strands are ready.");
						} else if (live.hairGroups > 0) {
							ImGuiMCP::TextColored(ImGuiMCP::ImVec4(0.4f, 1.0f, 0.4f, 1.0f), "%u TressFX strands move your hair.", live.tressFxStrands);
						}
						if (const double took = TressFx::GraphicsTime(); took > 0) {
							ImGuiMCP::SameLine();
							ImGuiMCP::TextDisabled("%.2f ms a frame on the graphics card", took);
						}
					}
					break;
				}
				if (chosen && availability == Availability::kAvailable) {
					int strands = Settings::GetTressFxStrands();
					if (ImGuiMCP::SliderInt("TressFX Strands", &strands, 100, 5000)) {
						Settings::SetTressFxStrands(strands);
						physicsChanged = true;
					}
					HelpText("The most strands a hair gets. More of them split it into finer wisps. Hair with few polygons has room for fewer, and above about 1500 there is hardly a difference to see, only a longer wait and more work for the graphics card.");
				}
				HelpText("SMP like: this mod's own physics, on the processor.");
				HelpText("AMD TressFX: strands along every lock of the same hair, moved by TressFX physics on the graphics card. The player and the 8 nearest NPCs get them.");
				HelpText("Back Hair Distance, the solver settings and Sleep Threshold do nothing to hair that AMD TressFX moves.");
			}

			float gravity = Settings::GetGravity();
			if (ImGuiMCP::SliderFloat("Gravity", &gravity, 0.0f, 1200.0f, "%.0f")) {
				Settings::SetGravity(gravity);
				physicsChanged = true;
			}

			float inertia = Settings::GetInertiaScale();
			if (ImGuiMCP::SliderFloat("Inertia Scale", &inertia, 0.0f, 2.0f, "%.2f")) {
				Settings::SetInertiaScale(inertia);
				physicsChanged = true;
			}

			float damping = Settings::GetDamping();
			if (ImGuiMCP::SliderFloat("Damping", &damping, 0.0f, 1.0f, "%.2f")) {
				Settings::SetDamping(damping);
				physicsChanged = true;
			}

			float stiffness = Settings::GetStiffness();
			if (ImGuiMCP::SliderFloat("Stiffness (Long Hair)", &stiffness, 0.0f, 1.0f, "%.2f")) {
				Settings::SetStiffness(stiffness);
				physicsChanged = true;
			}

			float shortStiff = Settings::GetShortHairStiffness();
			if (ImGuiMCP::SliderFloat("Short Hair Stiffness", &shortStiff, 0.0f, 1.0f, "%.2f")) {
				Settings::SetShortHairStiffness(shortStiff);
				physicsChanged = true;
			}

			float shortMotion = Settings::GetShortHairMotion();
			if (ImGuiMCP::SliderFloat("Short Hair Motion", &shortMotion, 0.0f, 2.0f, "%.2f")) {
				Settings::SetShortHairMotion(shortMotion);
				physicsChanged = true;
			}

			float bangMotion = Settings::GetBangMotion();
			if (ImGuiMCP::SliderFloat("Bang Motion", &bangMotion, 0.0f, 2.0f, "%.2f")) {
				const bool wasOn = Settings::GetBangMotion() > 0.0f;
				Settings::SetBangMotion(bangMotion);
				physicsChanged = true;
				if (wasOn != (Settings::GetBangMotion() > 0.0f)) {
					SimulationManager::RequestFullRefresh(true);  // the bangs gain or lose their own guides
				}
			}

			float idleMotion = Settings::GetIdleMotion();
			if (ImGuiMCP::SliderFloat("Idle Sway", &idleMotion, 0.0f, 2.0f, "%.2f")) {
				Settings::SetIdleMotion(idleMotion);
				physicsChanged = true;
			}

			float bundleStiff = Settings::GetBundleStiffness();
			if (ImGuiMCP::SliderFloat("Bundle Cohesion Stiffness", &bundleStiff, 0.0f, 1.0f, "%.2f")) {
				Settings::SetBundleStiffness(bundleStiff);
				physicsChanged = true;
			}

			float backDistance = Settings::GetBackHairDistance();
			if (ImGuiMCP::SliderFloat("Back Hair Distance", &backDistance, 0.0f, 1.0f, "%.2f")) {
				Settings::SetBackHairDistance(backDistance);
				physicsChanged = true;
			}
			HelpText("Lower it if long hair floats behind the back: 1 = as modeled, 0 = rests on the back.");

			float colMargin = Settings::GetCollisionMargin();
			if (ImGuiMCP::SliderFloat("Collision Margin", &colMargin, 0.0f, 2.0f, "%.2f")) {
				Settings::SetCollisionMargin(colMargin);
				physicsChanged = true;
			}

			int substeps = Settings::GetSolverSubsteps();
			if (ImGuiMCP::SliderInt("Solver Substeps (120Hz cap)", &substeps, 1, 8)) {
				Settings::SetSolverSubsteps(substeps);
				physicsChanged = true;
			}

			int iters = Settings::GetSolverIterations();
			if (ImGuiMCP::SliderInt("Solver Iterations", &iters, 1, 8)) {
				Settings::SetSolverIterations(iters);
				physicsChanged = true;
			}

			float sleepThresh = Settings::GetSleepThreshold();
			if (ImGuiMCP::SliderFloat("Sleep Threshold (0 = always active)", &sleepThresh, 0.0f, 5.0f, "%.2f")) {
				Settings::SetSleepThreshold(sleepThresh);
				physicsChanged = true;
			}

			bool enableCols = Settings::IsEnableCollisions();
			if (ImGuiMCP::Checkbox("Enable Head & Body Collisions", &enableCols)) {
				Settings::SetEnableCollisions(enableCols);
				physicsChanged = true;
			}

			bool multiBoneComp = Settings::IsEnableMultiBoneComp();
			if (ImGuiMCP::Checkbox("Multi-Bone Inverse Skinning Compensation", &multiBoneComp)) {
				Settings::SetEnableMultiBoneComp(multiBoneComp);
				physicsChanged = true;
			}

			if (physicsChanged) {
				SimulationManager::WakePlayerPhysics();
			}

			ImGuiMCP::Spacing();

			// --- Compatibility ---
			ImGuiMCP::SeparatorText("Compatibility");

			const auto dhhStatus = HeadgearInterop::GetDhhStatus();
			const auto statusColor = [&]() {
				switch (dhhStatus) {
				case HeadgearInterop::DhhStatus::kInteropActive:
					return ImGuiMCP::ImVec4(0.4f, 1.0f, 0.4f, 1.0f);
				case HeadgearInterop::DhhStatus::kDetectedLegacyFallback:
					return ImGuiMCP::ImVec4(1.0f, 0.85f, 0.3f, 1.0f);
				default:
					return ImGuiMCP::ImVec4(0.75f, 0.75f, 0.75f, 1.0f);
				}
			}();
			if (dhhStatus == HeadgearInterop::DhhStatus::kInteropActive) {
				ImGuiMCP::TextColored(
					statusColor,
					"Dynamic Helmet Hair: Interop Active (proto v%u)",
					HeadgearInterop::GetNegotiatedVersion());
			} else {
				ImGuiMCP::TextColored(statusColor, "Dynamic Helmet Hair: %s", HeadgearInterop::DhhStatusToString(dhhStatus));
			}

			bool respectDHH = Settings::IsRespectDynamicHelmetHair();
			if (ImGuiMCP::Checkbox("Respect Dynamic Helmet Hair", &respectDHH)) {
				Settings::SetRespectDynamicHelmetHair(respectDHH);
				if (respectDHH) {
					HeadgearInterop::SendPoseResendRequest(0x14);
				}
				SimulationManager::RequestFullRefresh();
			}
			HelpText("Follows Dynamic Helmet Hair exactly: hair DHH hides stays hidden, and hair DHH fits under headgear keeps simulating around DHH's fit (DHH stays unmodified).");

			{
				const auto companionSnap = SimulationManager::GetPlayerDiagnosticSnapshot();
				const auto& dc = companionSnap.dhhCompanion;
				if (dc.active) {
					const bool waiting = dc.phase.rfind("Waiting", 0) == 0;
					ImGuiMCP::TextColored(
						waiting ? ImGuiMCP::ImVec4(1.0f, 0.85f, 0.3f, 1.0f) : ImGuiMCP::ImVec4(0.4f, 1.0f, 0.4f, 1.0f),
						"Companion: %s | DHH: %s",
						dc.phase.c_str(),
						dc.dhhState.c_str());
					if (dc.dhhState == "Fitted" && dc.fitVerts > 0) {
						const float heldPct = 100.0f * static_cast<float>(dc.pinnedVerts) / static_cast<float>(dc.fitVerts);
						ImGuiMCP::Text(
							"DHH fit: '%s' (%s) | Held: %.1f%% (%u/%u) | Placed by DHH: %u",
							dc.headgear.c_str(),
							dc.hoodMode ? "Hood Mode" : "Open Helmet",
							heldPct,
							dc.pinnedVerts,
							dc.fitVerts,
							dc.dhhPlacedVerts);
						ImGuiMCP::Text(
							"Rest pose: %s | Hold level: %u",
							dc.pristineTrusted ? "confirmed" : "unconfirmed (re-read when headgear comes off)",
							dc.pinEscalation);
					}
					ImGuiMCP::Text(
						"Hand-offs: %llu | Hair rewritten by others: %llu | DHH re-applies: %llu",
						static_cast<unsigned long long>(dc.handoffs),
						static_cast<unsigned long long>(dc.foreignWrites),
						static_cast<unsigned long long>(dc.dhhReapplies));
				}
			}

			if (StrandHairCompat::IsInstalled()) {
				ImGuiMCP::TextColored(
					ImGuiMCP::ImVec4(0.4f, 1.0f, 0.4f, 1.0f),
					"StrandHair: installed, its strand hairs are left alone%s",
					SimulationManager::PlayerHasStrands() ? " (yours is one)" : "");
			}

			bool pauseUnhandled = Settings::IsPauseUnderUnhandledHeadgear();
			if (ImGuiMCP::Checkbox("Pause Under Unhandled Headgear", &pauseUnhandled)) {
				Settings::SetPauseUnderUnhandledHeadgear(pauseUnhandled);
				SimulationManager::RequestFullRefresh();
			}

			ImGuiMCP::Spacing();

			// --- Live Simulation Metrics ---
			const auto snap = SimulationManager::GetPlayerDiagnosticSnapshot();
			ImGuiMCP::SeparatorText("Live Simulation Metrics");

			const auto& lp = snap.livePhysics;
			const auto  simColor = lp.isSleeping
			                           ? ImGuiMCP::ImVec4(0.85f, 0.85f, 0.45f, 1.0f)
			                           : (lp.status == "Simulating"
			                                  ? ImGuiMCP::ImVec4(0.4f, 1.0f, 0.4f, 1.0f)
			                                  : ImGuiMCP::ImVec4(0.75f, 0.75f, 0.75f, 1.0f));
			ImGuiMCP::TextColored(simColor, "Status: %s", lp.status.c_str());
			ImGuiMCP::Text(
				"Frame Time: %.3f ms (solver %.3f ms + skinning %.3f ms)",
				lp.totalSimTimeMs,
				lp.solverTimeMs,
				lp.skinningTimeMs);
			ImGuiMCP::Text(
				"Active: %u chains | %u nodes | %u verts | %u colliders (%u hits)",
				lp.activeChains,
				lp.activeNodes,
				lp.activeVertices,
				lp.activeColliders,
				lp.collisionHits);
			ImGuiMCP::Text(
				"Head Motion: %.1f u/s | %.1f deg/s | Max Tip Disp: %.2f u",
				lp.headLinearSpeed,
				lp.headAngularSpeedDeg,
				lp.maxTipDisplacement);
			ImGuiMCP::Text(
				"NPCs: %u simulated on screen / %u tracked | %.3f ms",
				lp.npcSimulated,
				lp.npcTracked,
				lp.npcSimTimeMs);
			ImGuiMCP::Text(
				"Multi-Bone Comp: %s | OnVisible Guards: %llu",
				lp.multiBoneCompActive ? "Active" : "Inactive",
				static_cast<unsigned long long>(lp.overwriteGuards));
			if (lp.interopActive || lp.interopFittedShapes > 0) {
				const std::uint32_t totalVerts = lp.interopPinnedVerts + lp.interopSimulatedVerts;
				const float         pinnedPct  = totalVerts > 0
				                                     ? (100.0f * static_cast<float>(lp.interopPinnedVerts) / static_cast<float>(totalVerts))
				                                     : 0.0f;
				const float         simPct     = totalVerts > 0
				                                     ? (100.0f * static_cast<float>(lp.interopSimulatedVerts) / static_cast<float>(totalVerts))
				                                     : 0.0f;
				ImGuiMCP::Text(
					"Interop Fit: %s | %u shape(s) | Pinned: %.1f%% (%u) | Simulated: %.1f%% (%u)",
					lp.interopMode.c_str(),
					lp.interopFittedShapes,
					pinnedPct,
					lp.interopPinnedVerts,
					simPct,
					lp.interopSimulatedVerts);
			}

			if (ImGuiMCP::Button("Wake & Reset Pose")) {
				SimulationManager::WakeAndResetPlayerPhysics();
			}

			ImGuiMCP::Spacing();

			// --- Phase 2 Live Inspection ---
			ImGuiMCP::SeparatorText("Live Hair Inspection & Analysis");

			ImGuiMCP::Text(
				"Tracked Actors: %zu | Backed-Up Shapes: %zu | OnVisible: %llu",
				snap.trackedActorCount,
				snap.trackedShapeCount,
				static_cast<unsigned long long>(snap.visibleCallbacks));
			ImGuiMCP::Text(
				"Analysis Cache: %zu entries (%llu hits / %llu misses)",
				snap.cacheEntries,
				static_cast<unsigned long long>(snap.cacheHits),
				static_cast<unsigned long long>(snap.cacheMisses));

			if (snap.hasPlayerSnapshot) {
				ImGuiMCP::Text(
					"Player Policy: %s | Headgear: %s",
					snap.playerHeadgearPolicy.c_str(),
					snap.playerActiveHeadgear.empty() ? "<none>" : snap.playerActiveHeadgear.c_str());
				if (snap.hasHeadEllipsoid) {
					ImGuiMCP::Text(
						"Head Ellipsoid: center=(%.1f, %.1f, %.1f) radii=(%.1f, %.1f, %.1f)",
						snap.headCenter.x,
						snap.headCenter.y,
						snap.headCenter.z,
						snap.headRadii.x,
						snap.headRadii.y,
						snap.headRadii.z);
				}
				for (const auto& s : snap.playerShapes) {
					if (s.hasAnalysis) {
						ImGuiMCP::Text(
							"  [%s] %s | v=%u t=%u | chains=%u nodes=%u active=%u torn=%u (%.2fms)",
							Analysis::RegimeToString(s.regime),
							s.name.c_str(),
							s.vertexCount,
							s.triangleCount,
							s.chainCount,
							s.nodeCount,
							s.activeVertCount,
							s.tornEdgeCount,
							s.analysisTimeMs);
					} else {
						ImGuiMCP::Text(
							"  [%s] %s | v=%u t=%u | %s | hang=%.1f%s",
							HairDiscovery::SkipReasonToString(s.skipReason),
							s.name.c_str(),
							s.vertexCount,
							s.triangleCount,
							s.isMultiBone ? "multiBone" : "pureHead",
							s.roughHangDepth,
							s.isLikelyHairline ? " [HL]" : "");
					}
				}
			} else {
				HelpText("Load a save or enter game to inspect player hair geometry.");
			}

			if (ImGuiMCP::Button("Re-Inspect & Log Now")) {
				SimulationManager::DumpDiagnosticsToLog();
			}

			ImGuiMCP::Spacing();
			ImGuiMCP::Separator();
			ImGuiMCP::Spacing();

			// --- Persistence ---
			if (ImGuiMCP::Button("Save Settings")) {
				Settings::SetExcludeHairTokensString(g_excludeTokensBuf.data());
				g_saveFeedbackOk = Settings::Save();
				g_saveFeedbackTime = std::chrono::steady_clock::now();
				g_showSaveFeedback = true;
			}

			ImGuiMCP::SameLine();

			if (ImGuiMCP::Button("Reset to Defaults")) {
				Settings::ResetToDefaults();
				SyncBuffersFromSettings();
				SimulationManager::SetModEnabled(Settings::IsEnabled());
				SimulationManager::SetEnablePlayer(Settings::IsEnablePlayer());
				SimulationManager::SetEnableNPCs(Settings::IsEnableNPCs());
				SimulationManager::SetFollowersOnly(Settings::IsFollowersOnly());
				SimulationManager::SetEnableFemaleNPCs(Settings::IsEnableFemaleNPCs());
				SimulationManager::SetEnableMaleNPCs(Settings::IsEnableMaleNPCs());
				SimulationManager::RequestFullRefresh(true);
				g_saveFeedbackOk = Settings::Save();
				g_saveFeedbackTime = std::chrono::steady_clock::now();
				g_showSaveFeedback = true;
			}

			if (g_showSaveFeedback) {
				const double elapsed = std::chrono::duration<double>(
					std::chrono::steady_clock::now() - g_saveFeedbackTime).count();
				if (elapsed < 3.0) {
					ImGuiMCP::SameLine();
					if (g_saveFeedbackOk) {
						ImGuiMCP::TextColored(ImGuiMCP::ImVec4(0.4f, 1.0f, 0.4f, 1.0f), "Saved to DynamicHairPhysics.ini");
					} else {
						ImGuiMCP::TextColored(ImGuiMCP::ImVec4(1.0f, 0.4f, 0.4f, 1.0f), "Failed to save INI!");
					}
				} else {
					g_showSaveFeedback = false;
				}
			}
		}
	}

	void Register()
	{
		if (!Settings::IsEnableSMFMenu()) {
			logs::info("SKSE Menu Framework registration skipped (bEnableSMFMenu=false)");
			return;
		}
		if (!SKSEMenuFramework::IsInstalled()) {
			logs::info("SKSE Menu Framework not detected; skipping ImGui menu registration");
			return;
		}

		SKSEMenuFramework::SetSection("Dynamic Hair Physics");
		SKSEMenuFramework::AddSectionItem("Settings", RenderSettings);
		logs::info("Registered Dynamic Hair Physics menu with SKSE Menu Framework");
	}
}
