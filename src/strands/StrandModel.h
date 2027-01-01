#pragma once

#include "Gpu.h"
#include "MeshCollider.h"

#include <memory>
#include <span>
#include <vector>

// From StrandHair (see NOTICE.txt): its HairModel without what draws strands.
namespace DynamicHairPhysics::Strands
{
	// Lengths are game units. The defaults are StrandHair's, whose docs/AUTHORING.md explains every number.
	struct Physics
	{
		float         damping{ 0.03f };       // 0..1: how fast motion dies out
		float         stiffness{ 0.12f };     // 0..1: how firmly a strand keeps its own curve
		std::uint32_t shapePasses{ 1 };       // 0..10
		float         rootHold{ 0.25f };      // 0..1: how firmly hair near the scalp follows the head
		float         rootRange{ 0.3f };      // 0..1: the part of the strand rootHold reaches
		float         styleHold{ 1.0f };      // 0..1: how much of its own weight the style carries at rest
		float         weight{ 1.0f };         // times normal gravity
		float         shock{ 0.6f };          // 0..1: how much of the head's motion a strand takes on at once
		float         bounce{ 0.35f };        // 0..1: how much of what is left hair feels of the head's going up and down
		float         shockLimit{ 4000.0f };  // units/s^2: past this it takes on all of it
		float         maxSpeed{ 900.0f };     // units/s
		float         wind{ 1.0f };           // times the wind in the game
		float         cohesion{ 0.1f };       // 0..1: how firmly strands keep their place beside each other
		float         friction{ 0.35f };      // 0..1: against body and armor
		float         keepOffFace{ 0 };       // 0..1: how firmly hair beside the face is kept from swinging over it
		float         variety{ 0 };           // 0..2: how much strands differ from each other: StrandSet::varied

		bool operator==(const Physics&) const = default;
	};

	struct Collision
	{
		float margin{ 0.55f };    // units strands keep from skin and armor
		float thickness{ 1.0f };  // units: how much farther from it the uppermost strands stay than the lowest
		float cellSize{ 0.6f };   // units; smaller follows armor more closely and costs more

		bool operator==(const Collision&) const = default;
	};

	// Strands that move alike.
	struct StrandSet
	{
		// Of a point in StrandSet::loose: it goes with the head exactly.
		static constexpr float kFixed = -1;

		Physics            physics;
		std::vector<Vec3>  positions;  // strand after strand, root to tip, in head-bone space as the hair rests
		std::vector<float> loose;      // 0..1 for each of them: how freely it moves
		std::vector<Vec2>  varied;     // twice -1..1 for each strand, or none
	};

	struct ModelPart
	{
		Physics       physics;
		std::uint32_t strands{ 0 };
		std::uint32_t paddedStrands{ 0 };  // rounded up to what the shaders' thread groups need
		std::uint32_t firstPoint{ 0 };     // of its strands among those of all parts, without padding
		float         segmentLength{ 1 };  // average

		// Per point:
		Buffer initialPositions;
		Buffer restLengths;
		Buffer support;
		Buffer skinning;  // per strand: all of them hang on the head
		// Per strand, see Neighbours.h:
		Buffer neighbours;
		Buffer layers;
		Buffer varied;
	};

	// The strands of one hair, ready for the GPU. Read-only, shared by every actor who wears it.
	struct StrandModel
	{
		std::uint32_t          vertsPerStrand{ 0 };  // 8, 16, 32 or 64
		std::uint32_t          points{ 0 };          // of all strands
		std::vector<ModelPart> parts;
		Collision              collision;
		float                  reach{ 0 };  // how far from the head bone the longest strand can get

		// What a collider for it has to cover. Not all of what very long hair could get to: above the head and to the sides it is
		// not worth the cells. a_coarser: see CellsFor().
		[[nodiscard]] ColliderBox Space(float a_coarser = 1) const;

		// Only uses the device, so any thread will do. Throws GpuError.
		[[nodiscard]] static std::shared_ptr<const StrandModel> Build(const Gpu& a_gpu, std::uint32_t a_vertsPerStrand, const Collision& a_collision, std::span<const StrandSet> a_sets);
		// The same strands with other physics numbers: one for each part.
		[[nodiscard]] std::shared_ptr<const StrandModel> With(std::span<const Physics> a_physics) const;
	};

	// How many times larger the cells of the field may be that hair collides with, and how long a step of the physics, in seconds, for
	// someone who sees a_pixel units of it in a pixel.
	[[nodiscard]] inline float CellsFor(float a_pixel) { return a_pixel < 0.13f ? 1.0f : a_pixel < 0.3f ? 1.5f : 2.0f; }
	[[nodiscard]] inline float StepFor(float a_pixel) { return a_pixel < 0.13f ? 1.0f / 120 : 1.0f / 60; }
}
