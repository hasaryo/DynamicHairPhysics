#pragma once

// Game-facing half of the Dynamic Helmet Hair companion mode.
//
// DHP never talks to Dynamic Helmet Hair (DHH) and never needs a modified DHH: it mirrors DHH's settings and its
// headgear classification (DHH 1.3.4, HeadgearInspector.cpp / HairSolver.cpp) to know, for any actor, whether
// DHH is hiding the hair, fitting it under headgear, or leaving it alone, and it extracts the same helmet
// triangles DHH raycasts against. SimulationManager uses this to hand the hair over to DHH and take it back.

#include "DhhCompatCore.h"

#include <cstdint>
#include <string>
#include <vector>

namespace DynamicHairPhysics::DhhCompat
{
	// What DHH is doing with an actor's hair right now (DHH UpdateActorHeadgear outcome).
	enum class DhhState : std::uint8_t
	{
		kNotHandled,  // DHH not installed, disabled, or this NPC is not one DHH manages
		kNoHeadgear,  // no hair-relevant headgear: DHH leaves the hair alone
		kHidden,      // slot-30 / sForceHideHair headgear: DHH keeps the hair hidden
		kFitted,      // hair-slot headgear: DHH shows the hair and fits it under the headgear
		kSuspended    // transmog shows another addon for the worn headgear: DHH restored the hair and waits
	};

	[[nodiscard]] const char* StateToString(DhhState a_state) noexcept;

	struct DhhView
	{
		DhhState                        state{ DhhState::kNotHandled };
		RE::TESObjectARMO*              activeHeadgear{ nullptr };
		bool                            hasHiddenHairHeadgear{ false };
		bool                            isPreHood{ false };
		bool                            isForceOpen{ false };
		bool                            hasBodySlot{ false };
		bool                            hasHeadSlot30{ false };
		bool                            hasHairOrLongHairSlot{ false };
		std::uint64_t                   headgear3DFingerprint{ 0 };
		std::vector<RE::TESObjectARMO*> wornHeadArmors;
		std::vector<RE::TESObjectARMO*> wornWigArmors;
		// Changes whenever DHH would re-run its fit (state, headgear, its 3D, wigs or DHH's settings).
		std::uint64_t signature{ 0 };
	};

	// PostLoad: detects DynamicHelmetHair.dll and reads its INI files.
	void Initialize();

	[[nodiscard]] bool IsInstalled() noexcept;

	// Re-reads DHH's MCM Helper INI when it changed on disk (DHH reloads it when the Journal menu closes).
	// Returns true when the mirrored settings changed.
	bool ReloadMcmIfChanged();

	[[nodiscard]] Core::DhhSettings GetSettings();
	[[nodiscard]] std::uint64_t     GetSettingsRevision() noexcept;

	[[nodiscard]] bool IsWigArmor(const RE::TESObjectARMO* a_armor, RE::TESRace* a_race);

	// True for armor DHH looks at: head / hair / long-hair / circlet slots, or a wig.
	[[nodiscard]] bool IsHeadgearRelevantForm(const RE::TESForm* a_form, RE::TESRace* a_race);

	[[nodiscard]] DhhView EvaluateActor(RE::Actor* a_actor);

	// The helmet DHH raycasts against, in head-bone space, plus DHH's skull origin and rim profile.
	struct FitContext
	{
		bool              hasGeometry{ false };
		bool              hoodMode{ false };          // DHH Hood Mode (index-buffer trim) is active
		bool              degradedToHidden{ false };  // hood with iHoodHairMode=0: DHH hides the hair
		Core::TriangleBVH helmet;
		Core::Aabb        helmetAabb;
		Math::Vec3        origin{};
		bool              originFromHead{ false };
		Core::RimProfile  rim;
		Core::CutoutGrid  cutouts;
		std::size_t       triangleCount{ 0 };
	};

	[[nodiscard]] FitContext BuildFitContext(RE::Actor* a_actor, RE::BSFaceGenNiNode* a_faceNode, const DhhView& a_view);
}
