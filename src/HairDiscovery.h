#pragma once

#include "HeadgearInterop.h"
#include "MathTypes.h"
#include "PhysicsSolver.h"

#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace DynamicHairPhysics::HairDiscovery
{
	enum class SkipReason : std::uint8_t
	{
		kNone = 0,
		kCollisionProxy,
		kAlreadySmpExtraData,
		kAlreadySmpBones,
		kNonHairName,
		kUserExcluded,
		kNoHeadBone,
		kStaticUnreadable,     // a static mesh that cannot be animated; skipDetail says why
		kStaticPartOfSmpHair,  // clasps, hair bands: authored to stay rigid while SMP moves the strands
		kTooShortRough,
		kInvalidDynamicData
	};

	enum class WeightSource : std::uint8_t
	{
		kNone = 0,
		kSkinDataBoneVertData,
		kSkinPartitionWeights,
		kRawVertexDataSkinning
	};

	struct HairShapeReport
	{
		std::string     shapeName;
		RE::BSTriShape* shape{ nullptr };
		bool            isStatic{ false };  // a plain BSTriShape (HG Hairdos, wigs): its vertices are in its skin partition
		SkipReason      skipReason{ SkipReason::kNone };
		const char*     skipDetail{ nullptr };

		std::uint32_t vertexCount{ 0 };
		std::uint32_t triangleCount{ 0 };
		bool          hasRawIndexData{ false };
		bool          hasTriList{ false };

		std::uint32_t            boneCount{ 0 };
		std::vector<std::string> boneNames;
		bool                     hasHeadBone{ false };
		bool                     isMultiBone{ false };
		std::vector<std::string> nonHeadBoneNames;

		WeightSource    weightSource{ WeightSource::kNone };
		std::uint32_t   nonHeadWeightedVerts{ 0 };
		std::uint32_t   maxBoneInfluences{ 0 };
		RE::NiTransform skinToHeadBone{};
		Math::AABB      headSpaceAABB{};
		float           roughHangDepth{ 0.0f };
		bool            isLikelyHairlineCompanion{ false };

		std::vector<Math::Vec3>    headVerts;
		std::vector<std::uint32_t> triIndices;
	};

	struct HeadEllipsoid
	{
		bool        valid{ false };
		std::string sourceName;
		Math::AABB  headAABB{};
		Math::Vec3  center{ 0.0f, 1.5f, 5.5f };
		Math::Vec3  radii{ 8.5f, 10.5f, 10.5f };
		std::shared_ptr<const Physics::FaceSurface> face;  // null when the head mesh shows no face
	};

	enum class CollisionBoneId : std::size_t
	{
		kHead = 0,
		kNeck,
		kSpine2,
		kSpine1,
		kSpine0,
		kPelvis,
		kLClavicle,
		kRClavicle,
		kLUpperArm,
		kRUpperArm,
		kLForearm,
		kRForearm,
		kLBreast,
		kRBreast,
		kCount
	};

	struct SkeletonBoneCache
	{
		static constexpr std::size_t kBoneCount = static_cast<std::size_t>(CollisionBoneId::kCount);

		std::array<RE::NiPointer<RE::NiAVObject>, kBoneCount> bones;

		void Refresh(RE::NiAVObject* a_actorRoot);
		void SampleHeadSpacePositions(
			std::array<Math::Vec3, kBoneCount>& a_outPositions,
			std::array<bool, kBoneCount>&       a_outValid) const;
	};

	struct FittedCapsuleSpec
	{
		bool  valid{ false };
		float radius{ 0.0f };
		float fwdOffset{ 0.0f };
		float upOffset{ 0.0f };
		float outOffset{ 0.0f };
	};

	struct BodySurfaceProfile
	{
		bool          valid{ false };
		std::uint64_t armorFingerprint{ 0 };
		std::uint32_t extractedShapes{ 0 };
		std::uint32_t extractedVerts{ 0 };
		std::uint32_t torsoSamples{ 0 };
		std::uint32_t limbSamples{ 0 };
		bool          hasEquippedBodyArmor{ false };
		float         bindNeckToSpine2Len{ 22.0f };

		// Bind-pose Head bone in bind torso space, read from a skinned mesh that links the Head bone to the torso.
		// The rest pose is draped against the body in this relation, the one the hair and armor were authored in.
		bool            hasBindHead{ false };
		Math::Transform bindHeadToTorso{};
		Math::Vec3      bindNeckInTorso{};
		std::string     bindHeadSource;
		// How far (units) the live Neck sat from the Neck position locked at the first reading (0 if not locked):
		// animation moving the Neck, which the rest frame no longer follows.
		float           neckLockDrift{ 0.0f };

		Physics::TorsoSurfaceGrid torsoGrid{};

		FittedCapsuleSpec neck{};
		FittedCapsuleSpec lShoulder{};
		FittedCapsuleSpec rShoulder{};
		FittedCapsuleSpec lPauldron{};
		FittedCapsuleSpec rPauldron{};
		FittedCapsuleSpec lUpperArm{};
		FittedCapsuleSpec rUpperArm{};
		FittedCapsuleSpec lForearm{};
		FittedCapsuleSpec rForearm{};
		FittedCapsuleSpec lBreast{};
		FittedCapsuleSpec rBreast{};
	};

	struct ActorInspectionResult
	{
		RE::FormID                           actorFormID{ 0 };
		std::string                          actorName;
		bool                                 isPlayer{ false };
		HeadgearInterop::ActorHeadgearStatus headgearStatus{};
		RE::BSFaceGenNiNode*                 faceNode{ nullptr };
		HeadEllipsoid                        headEllipsoid{};
		SkeletonBoneCache                    bones{};
		BodySurfaceProfile                   bodySurface{};

		std::vector<HairShapeReport> candidateShapes;
		std::vector<HairShapeReport> allShapeReports;
		std::uint32_t                skippedStaticCount{ 0 };
		std::uint32_t                skippedProxyCount{ 0 };
	};

	[[nodiscard]] const char* SkipReasonToString(SkipReason a_reason) noexcept;
	[[nodiscard]] const char* WeightSourceToString(WeightSource a_source) noexcept;
	[[nodiscard]] const char* CollisionBoneLabel(CollisionBoneId a_id) noexcept;

	[[nodiscard]] std::uint64_t         ComputeBodyArmorFingerprint(RE::Actor* a_actor);
	[[nodiscard]] ActorInspectionResult InspectActor(RE::Actor* a_actor);
	// Forgets the per-skeleton Neck readings the rest frame is locked to (on load / new game).
	void                                ClearRestFrameLocks();
}
