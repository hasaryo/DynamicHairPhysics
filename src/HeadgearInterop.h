#pragma once

#include "DHHInteropProtocol.h"
#include "DhhCompat.h"
#include "MathTypes.h"
#include "PhysicsSolver.h"

#include <cstdint>
#include <string>
#include <vector>

namespace DynamicHairPhysics::HeadgearInterop
{
	inline constexpr const char* kDhhPluginName = DhhDshInterop::kDhhPluginName;
	inline constexpr const char* kSelfPluginName = DhhDshInterop::kDshPluginName;

	enum class DhhStatus : std::uint8_t
	{
		kNotInstalled,
		kDetectedLegacyFallback,
		kInteropActive
	};

	enum class HeadgearPolicy : std::uint8_t
	{
		kNormal,
		kHiddenUnderHeadgear,
		kInteropFitted,
		kDeferredToLegacyDHH,
		kDhhFitted  // stock Dynamic Helmet Hair fits the hair; DHP simulates around that fit (companion mode)
	};

	struct CachedInteropPose
	{
		RE::FormID                 headgearFormID{ 0 };
		std::string                shapeName;
		std::uint32_t              vertexCount{ 0 };
		std::vector<Math::Vec3>    fittedHeadPositions;
		std::vector<Math::Vec3>    fittedSkinPositions;
		std::vector<float>         interiorPinWeights;
		bool                       isHoodMode{ false };
		bool                       hasHelmetShell{ false };
		Physics::EllipsoidCollider helmetShell{};
		float                      helmetRimMinZ{ -100.0f };
		std::uint64_t              poseRevision{ 0 };
	};

	struct ActorHeadgearStatus
	{
		HeadgearPolicy                  policy{ HeadgearPolicy::kNormal };
		RE::FormID                      activeHeadgearFormID{ 0 };
		std::string                     activeHeadgearName;
		bool                            hasHeadSlot30{ false };
		bool                            hasHairOrLongHairSlot{ false };
		std::vector<RE::TESObjectARMO*> wornHeadArmors;
		std::vector<RE::TESObjectARMO*> wornWigArmors;
		bool                            dhhCompanion{ false };  // stock DHH present and respected
		DhhCompat::DhhView              dhhView{};
	};

	void InitializeAtPostLoad();
	void InitializeAtPostPostLoad();

	[[nodiscard]] DhhStatus     GetDhhStatus() noexcept;
	// Stock (unmodified) Dynamic Helmet Hair is installed, respected, and DHP mirrors it.
	[[nodiscard]] bool          IsDhhCompanionMode() noexcept;
	[[nodiscard]] std::uint32_t GetNegotiatedVersion() noexcept;
	[[nodiscard]] const char*   DhhStatusToString(DhhStatus a_status) noexcept;
	[[nodiscard]] const char*   PolicyToString(HeadgearPolicy a_policy) noexcept;

	void CleanupActor(RE::FormID a_actorID);
	void ClearAll();

	[[nodiscard]] bool HasActorInteropPoses(RE::FormID a_actorID);

	[[nodiscard]] bool TryGetInteropPose(
		RE::FormID                   a_actorID,
		const RE::BSDynamicTriShape* a_shape,
		CachedInteropPose&           a_outPose);

	void SendInteropClaim(
		RE::FormID                   a_actorID,
		const RE::BSDynamicTriShape* a_shape,
		std::uint32_t                a_vertexCount);

	void SendInteropRelease(
		RE::FormID                   a_actorID,
		const RE::BSDynamicTriShape* a_shape);

	void SendPoseResendRequest(RE::FormID a_actorID);

	[[nodiscard]] ActorHeadgearStatus QueryActorHeadgearStatus(RE::Actor* a_actor);
}
