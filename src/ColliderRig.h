#pragma once

#include "HairDiscovery.h"
#include "MathTypes.h"
#include "PhysicsSolver.h"
#include "RestFrame.h"

#include <array>

namespace DynamicHairPhysics::ColliderRig
{
	[[nodiscard]] Physics::ColliderSet BuildHeadSpaceColliders(
		const HairDiscovery::HeadEllipsoid&       a_headEllipsoid,
		const HairDiscovery::SkeletonBoneCache&   a_bones,
		Math::Transform*                          a_outHeadWorld = nullptr,
		const HairDiscovery::BodySurfaceProfile*  a_bodySurface = nullptr);

	// Builds the collider set with the torso hung under the head in the bind-pose relation (skin data when available,
	// else the vanilla reference lean), so rest-pose clearance matches bind-pose hair vertices even mid-animation.
	[[nodiscard]] Physics::ColliderSet BuildNeutralRestColliders(
		const HairDiscovery::HeadEllipsoid&       a_headEllipsoid,
		const HairDiscovery::SkeletonBoneCache&   a_bones,
		Math::Transform*                          a_outHeadWorld = nullptr,
		const HairDiscovery::BodySurfaceProfile*  a_bodySurface = nullptr);

	// The head<->torso relation BuildNeutralRestColliders uses for this actor.
	[[nodiscard]] RestFrame::BindHeadFrame ResolveBindHeadFrame(
		const std::array<Math::Vec3, HairDiscovery::SkeletonBoneCache::kBoneCount>& a_pos,
		const std::array<bool, HairDiscovery::SkeletonBoneCache::kBoneCount>&       a_valid,
		const HairDiscovery::BodySurfaceProfile*                                    a_bodySurface) noexcept;
}
