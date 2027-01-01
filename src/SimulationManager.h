#pragma once

#include "HairAnalyzer.h"
#include "HairDiscovery.h"
#include "HeadgearInterop.h"

#include <cstdint>
#include <string>
#include <vector>

namespace DynamicHairPhysics
{
	struct DiagnosticShapeInfo
	{
		std::string               name;
		std::uint32_t             vertexCount{ 0 };
		std::uint32_t             triangleCount{ 0 };
		bool                      isMultiBone{ false };
		std::uint32_t             boneCount{ 0 };
		std::uint32_t             nonHeadWeightedVerts{ 0 };
		std::string               weightSource;
		float                     roughHangDepth{ 0.0f };
		bool                      isLikelyHairline{ false };
		HairDiscovery::SkipReason skipReason{ HairDiscovery::SkipReason::kNone };

		bool                 hasAnalysis{ false };
		Analysis::HairRegime regime{ Analysis::HairRegime::kRigidSkip };
		std::uint32_t        chainCount{ 0 };
		std::uint32_t        nodeCount{ 0 };
		std::uint32_t        activeVertCount{ 0 };
		std::uint32_t        tornEdgeCount{ 0 };
		double               analysisTimeMs{ 0.0 };
		std::string          analysisSummary;
	};

	struct LivePhysicsMetrics
	{
		std::string   status{ "Inactive" };
		double        solverTimeMs{ 0.0 };
		double        skinningTimeMs{ 0.0 };
		double        totalSimTimeMs{ 0.0 };
		std::uint32_t hairGroups{ 0 };
		std::uint32_t tressFxGroups{ 0 };  // of them, those the "AMD TressFX" mode moves
		std::uint32_t tressFxStrands{ 0 };
		std::uint32_t activeChains{ 0 };
		std::uint32_t activeNodes{ 0 };
		std::uint32_t activeVertices{ 0 };
		std::uint32_t activeColliders{ 0 };
		std::uint32_t collisionHits{ 0 };
		float         headLinearSpeed{ 0.0f };
		float         headAngularSpeedDeg{ 0.0f };
		float         maxTipDisplacement{ 0.0f };
		bool          isSleeping{ false };
		bool          multiBoneCompActive{ false };
		std::uint64_t overwriteGuards{ 0 };
		bool          interopActive{ false };
		std::string   interopMode{ "None" };
		std::uint32_t interopFittedShapes{ 0 };
		std::uint32_t interopPinnedVerts{ 0 };
		std::uint32_t interopSimulatedVerts{ 0 };
		// NPC hair physics (last frame)
		std::uint32_t npcTracked{ 0 };
		std::uint32_t npcSimulated{ 0 };
		double        npcSimTimeMs{ 0.0 };
	};

	// Dynamic Helmet Hair companion mode (stock DHH, no handshake): player status.
	struct DhhCompanionDiag
	{
		bool          active{ false };
		std::string   phase{ "Off" };
		std::string   dhhState{ "NotHandled" };
		std::string   headgear;
		bool          hoodMode{ false };
		bool          pristineTrusted{ true };
		std::uint32_t fitShapes{ 0 };
		std::uint32_t fitVerts{ 0 };
		std::uint32_t pinnedVerts{ 0 };
		std::uint32_t dhhPlacedVerts{ 0 };
		std::uint32_t pinEscalation{ 0 };
		std::uint64_t handoffs{ 0 };
		std::uint64_t foreignWrites{ 0 };
		std::uint64_t dhhReapplies{ 0 };
	};

	struct DiagnosticSnapshot
	{
		std::size_t                      trackedActorCount{ 0 };
		std::size_t                      trackedShapeCount{ 0 };
		std::uint64_t                    visibleCallbacks{ 0 };
		std::size_t                      cacheEntries{ 0 };
		std::uint64_t                    cacheHits{ 0 };
		std::uint64_t                    cacheMisses{ 0 };
		bool                             hasPlayerSnapshot{ false };
		std::string                      playerHeadgearPolicy;
		std::string                      playerActiveHeadgear;
		bool                             hasHeadEllipsoid{ false };
		Math::Vec3                       headCenter{};
		Math::Vec3                       headRadii{};
		std::vector<DiagnosticShapeInfo> playerShapes;
		LivePhysicsMetrics               livePhysics{};
		DhhCompanionDiag                 dhhCompanion{};
	};

	class SimulationManager final :
		public RE::BSTEventSink<RE::TESEquipEvent>,
		public RE::BSTEventSink<SKSE::NiNodeUpdateEvent>,
		public RE::BSTEventSink<RE::MenuOpenCloseEvent>,
		public RE::BSTEventSink<RE::TESObjectLoadedEvent>,
		public RE::BSTEventSink<RE::TESDeathEvent>
	{
	public:
		static SimulationManager* GetSingleton();
		static void               Register();
		static void               OnPostLoadGame();
		static void               OnNewGame();
		static void               SetModEnabled(bool a_enabled);
		static void               SetEnablePlayer(bool a_enabled);
		static void               SetEnableNPCs(bool a_enabled);
		static void               SetFollowersOnly(bool a_followersOnly);
		static void               SetEnableFemaleNPCs(bool a_enabled);
		static void               SetEnableMaleNPCs(bool a_enabled);
		// a_analysisSettingsChanged: settings that feed the hair analysis changed, so cached analyses made with the old
		// values are dropped (each value is cached separately, so they would otherwise pile up).
		static void               RequestFullRefresh(bool a_analysisSettingsChanged = false);

		// StrandHair draws the player's hair, so DHP leaves it alone (updated each frame).
		[[nodiscard]] static bool PlayerHasStrands() noexcept;
		static void               WakePlayerPhysics();
		static void               WakeAndResetPlayerPhysics();
		static void               OnInteropPoseUpdated(RE::FormID a_actorID);
		static void               OnInteropPoseCleared(RE::FormID a_actorID);
		static void               DumpDiagnosticsToLog();

		[[nodiscard]] static DiagnosticSnapshot GetPlayerDiagnosticSnapshot();

		RE::BSEventNotifyControl ProcessEvent(
			const RE::TESEquipEvent*               a_event,
			RE::BSTEventSource<RE::TESEquipEvent>* a_eventSource) override;

		RE::BSEventNotifyControl ProcessEvent(
			const SKSE::NiNodeUpdateEvent*               a_event,
			RE::BSTEventSource<SKSE::NiNodeUpdateEvent>* a_eventSource) override;

		RE::BSEventNotifyControl ProcessEvent(
			const RE::MenuOpenCloseEvent*               a_event,
			RE::BSTEventSource<RE::MenuOpenCloseEvent>* a_eventSource) override;

		RE::BSEventNotifyControl ProcessEvent(
			const RE::TESObjectLoadedEvent*               a_event,
			RE::BSTEventSource<RE::TESObjectLoadedEvent>* a_eventSource) override;

		RE::BSEventNotifyControl ProcessEvent(
			const RE::TESDeathEvent*               a_event,
			RE::BSTEventSource<RE::TESDeathEvent>* a_eventSource) override;

	private:
		SimulationManager() = default;
		~SimulationManager() override = default;
		SimulationManager(const SimulationManager&) = delete;
		SimulationManager(SimulationManager&&) = delete;
		SimulationManager& operator=(const SimulationManager&) = delete;
		SimulationManager& operator=(SimulationManager&&) = delete;
	};
}
