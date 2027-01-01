#pragma once

#include <cstdint>
#include <string>
#include <string_view>

namespace DynamicHairPhysics::Settings
{
	void Load();
	bool Save();
	void ResetToDefaults();

	// [General]
	[[nodiscard]] bool         IsEnabled() noexcept;
	void                       SetEnabled(bool a_enabled) noexcept;
	[[nodiscard]] bool         IsEnablePlayer() noexcept;
	void                       SetEnablePlayer(bool a_enabled) noexcept;
	[[nodiscard]] bool         IsEnableNPCs() noexcept;
	void                       SetEnableNPCs(bool a_enabled) noexcept;
	[[nodiscard]] bool         IsFollowersOnly() noexcept;
	void                       SetFollowersOnly(bool a_followersOnly) noexcept;
	// NPC filter by the actor base's sex (the player is governed by IsEnablePlayer only).
	[[nodiscard]] bool         IsEnableFemaleNPCs() noexcept;
	void                       SetEnableFemaleNPCs(bool a_enabled) noexcept;
	[[nodiscard]] bool         IsEnableMaleNPCs() noexcept;
	void                       SetEnableMaleNPCs(bool a_enabled) noexcept;
	[[nodiscard]] float        GetMaxNPCDistance() noexcept;
	void                       SetMaxNPCDistance(float a_value) noexcept;
	[[nodiscard]] std::int32_t GetMaxSimulatedActors() noexcept;
	void                       SetMaxSimulatedActors(std::int32_t a_value) noexcept;
	[[nodiscard]] bool         IsEnableSMFMenu() noexcept;
	void                       SetEnableSMFMenu(bool a_enabled) noexcept;
	[[nodiscard]] bool         IsDebugLogging() noexcept;
	void                       SetDebugLogging(bool a_enabled) noexcept;

	// [Physics] What moves the hair: this mod's own solver and its guides, or TressFX strands on the graphics card. This is what was
	// chosen; TressFx::IsActive() tells whether it can be done.
	enum class PhysicsMode : std::int32_t
	{
		kSmpLike = 0,
		kTressFx = 1
	};
	[[nodiscard]] PhysicsMode GetPhysicsMode() noexcept;
	void                      SetPhysicsMode(PhysicsMode a_mode) noexcept;

	// [HairAnalysis]
	[[nodiscard]] float       GetMinHangLength() noexcept;
	void                      SetMinHangLength(float a_value) noexcept;
	[[nodiscard]] bool        IsEnableShortHair() noexcept;
	void                      SetEnableShortHair(bool a_enabled) noexcept;
	[[nodiscard]] float       GetShortHairThreshold() noexcept;
	void                      SetShortHairThreshold(float a_value) noexcept;
	[[nodiscard]] std::string GetExcludeHairTokensString();
	void                      SetExcludeHairTokensString(std::string_view a_csv);
	[[nodiscard]] bool        MatchesExcludeHairToken(std::string_view a_shapeName);

	// [Physics]
	[[nodiscard]] float        GetGravity() noexcept;
	void                       SetGravity(float a_value) noexcept;
	[[nodiscard]] float        GetInertiaScale() noexcept;
	void                       SetInertiaScale(float a_value) noexcept;
	[[nodiscard]] float        GetDamping() noexcept;
	void                       SetDamping(float a_value) noexcept;
	[[nodiscard]] float        GetStiffness() noexcept;
	void                       SetStiffness(float a_value) noexcept;
	[[nodiscard]] float        GetShortHairStiffness() noexcept;
	void                       SetShortHairStiffness(float a_value) noexcept;
	[[nodiscard]] float        GetShortHairMotion() noexcept;
	void                       SetShortHairMotion(float a_value) noexcept;
	[[nodiscard]] float        GetBangMotion() noexcept;
	void                       SetBangMotion(float a_value) noexcept;
	[[nodiscard]] float        GetIdleMotion() noexcept;
	void                       SetIdleMotion(float a_value) noexcept;
	[[nodiscard]] float        GetBundleStiffness() noexcept;
	void                       SetBundleStiffness(float a_value) noexcept;
	// Strands a hair gets in the "AMD TressFX" mode, at most.
	[[nodiscard]] std::int32_t GetTressFxStrands() noexcept;
	void                       SetTressFxStrands(std::int32_t a_value) noexcept;
	[[nodiscard]] float        GetBackHairDistance() noexcept;
	void                       SetBackHairDistance(float a_value) noexcept;
	[[nodiscard]] float        GetCollisionMargin() noexcept;
	void                       SetCollisionMargin(float a_value) noexcept;
	[[nodiscard]] std::int32_t GetSolverSubsteps() noexcept;
	void                       SetSolverSubsteps(std::int32_t a_value) noexcept;
	[[nodiscard]] std::int32_t GetSolverIterations() noexcept;
	void                       SetSolverIterations(std::int32_t a_value) noexcept;
	[[nodiscard]] float        GetSleepThreshold() noexcept;
	void                       SetSleepThreshold(float a_value) noexcept;
	[[nodiscard]] bool         IsEnableCollisions() noexcept;
	void                       SetEnableCollisions(bool a_enabled) noexcept;
	[[nodiscard]] bool         IsEnableMultiBoneComp() noexcept;
	void                       SetEnableMultiBoneComp(bool a_enabled) noexcept;

	// [Compatibility]
	[[nodiscard]] bool IsRespectDynamicHelmetHair() noexcept;
	void               SetRespectDynamicHelmetHair(bool a_enabled) noexcept;
	[[nodiscard]] bool IsPauseUnderUnhandledHeadgear() noexcept;
	void               SetPauseUnderUnhandledHeadgear(bool a_enabled) noexcept;
}
