#pragma once

#include <cstdint>

namespace DhhDshInterop
{
	inline constexpr std::uint32_t kProtocolVersion = 2;
	inline constexpr const char*   kDhhPluginName = "Dynamic Helmet Hair";
	inline constexpr const char*   kDshPluginName = "Dynamic Hair Physics";

	// Capability flags exchanged in HandshakePayload::capabilities
	inline constexpr std::uint32_t kCapFittedPose = 1u << 0;
	inline constexpr std::uint32_t kCapInteriorPinMask = 1u << 1;
	inline constexpr std::uint32_t kCapHelmetShellApprox = 1u << 2;
	inline constexpr std::uint32_t kCapOwnershipYield = 1u << 3;
	inline constexpr std::uint32_t kCapRestPoseQuery = 1u << 4;

	enum class MessageType : std::uint32_t
	{
		kQueryInterop = 0x44484801u,            // DSH -> DHH: initiate bidirectional handshake
		kInteropReady = 0x44484802u,            // DHH <-> DSH: confirm protocol version & capabilities
		kActorHeadgearPoseUpdate = 0x44484803u, // DHH -> DSH: fitted pose + interior pin mask + shell
		kActorHeadgearCleared = 0x44484804u,    // DHH -> DSH: actor unequipped headgear or DHH disabled
		kActorInteropClaim = 0x44484805u,       // DSH -> DHH: DSH owns dynamicData writes on shape
		kActorInteropRelease = 0x44484806u,     // DSH -> DHH: DSH yields ownership back to DHH
		kQueryOriginalRestPose = 0x44484807u,   // DHH -> DSH: read unmodified rest positions synchronously
		kRequestActorPoseResend = 0x44484808u   // DSH -> DHH: request DHH re-dispatch cached poses for actor
	};

	struct Vec3POD
	{
		float x{ 0.0f };
		float y{ 0.0f };
		float z{ 0.0f };
	};

	struct HandshakePayload
	{
		std::uint32_t version{ kProtocolVersion };
		std::uint32_t structSize{ sizeof(HandshakePayload) };
		std::uint32_t capabilities{
			kCapFittedPose | kCapInteriorPinMask | kCapHelmetShellApprox | kCapOwnershipYield | kCapRestPoseQuery
		};
	};

	// Coordinate space contract:
	//   - fittedHeadPositions: vertex positions in Actor Head bone space ('NPC Head [Head]')
	//   - fittedSkinPositions: vertex positions in BSDynamicTriShape::dynamicData space (skin space)
	//   - interiorPinWeights:  [0.0 .. 1.0] per vertex (1.0 = locked inside headgear, 0.0 = free exterior)
	//   - All array pointers and shapeName are owned by DHH and valid ONLY synchronously during Dispatch().
	struct ActorHeadgearPosePayload
	{
		std::uint32_t  version{ kProtocolVersion };
		std::uint32_t  structSize{ sizeof(ActorHeadgearPosePayload) };
		std::uint32_t  actorFormID{ 0 };
		std::uint32_t  headgearFormID{ 0 };
		const void*    shapePtr{ nullptr };
		const char*    shapeName{ nullptr };
		std::uint32_t  vertexCount{ 0 };
		const Vec3POD* fittedHeadPositions{ nullptr };
		const Vec3POD* fittedSkinPositions{ nullptr };
		const float*   interiorPinWeights{ nullptr };
		std::uint8_t   isHoodMode{ 0 };
		std::uint8_t   hasHelmetShell{ 0 };
		std::uint16_t  reserved0{ 0 };
		Vec3POD        helmetShellCenter{};
		Vec3POD        helmetShellRadii{};
		float          helmetRimMinZ{ -100.0f };
	};

	struct ActorHeadgearClearedPayload
	{
		std::uint32_t version{ kProtocolVersion };
		std::uint32_t structSize{ sizeof(ActorHeadgearClearedPayload) };
		std::uint32_t actorFormID{ 0 };
		std::uint32_t reasonFlags{ 0 };
	};

	struct ActorInteropOwnershipPayload
	{
		std::uint32_t version{ kProtocolVersion };
		std::uint32_t structSize{ sizeof(ActorInteropOwnershipPayload) };
		std::uint32_t actorFormID{ 0 };
		const void*   shapePtr{ nullptr }; // nullptr when releasing all shapes on the actor
		std::uint32_t vertexCount{ 0 };
	};

	// Synchronous rest-pose query dispatched by DHH to DSH inside EnsureBackupLocked().
	// DSH writes original unmodified skin-space positions into outSkinPositions[0..vertexCount)
	// and sets outHandled = 1 if a valid backup matching shapePtr (+ optional expectedDynamicDataPtr) exists.
	struct OriginalRestPoseQueryPayload
	{
		std::uint32_t version{ kProtocolVersion };
		std::uint32_t structSize{ sizeof(OriginalRestPoseQueryPayload) };
		std::uint32_t actorFormID{ 0 };
		const void*   shapePtr{ nullptr };
		const void*   expectedDynamicDataPtr{ nullptr };
		std::uint32_t vertexCount{ 0 };
		Vec3POD*      outSkinPositions{ nullptr };
		std::uint8_t  outHandled{ 0 };
		std::uint8_t  pad[3]{};
	};

	struct ActorPoseResendPayload
	{
		std::uint32_t version{ kProtocolVersion };
		std::uint32_t structSize{ sizeof(ActorPoseResendPayload) };
		std::uint32_t actorFormID{ 0 };
	};
}
