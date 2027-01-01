#pragma once

#include "VectorMath.h"

#include <cstdint>
#include <span>
#include <vector>

// From StrandHair (see NOTICE.txt), for strands that a mesh hangs on.
namespace DynamicHairPhysics::Strands
{
	// Which strands of a hair lie side by side in the shape the author gave it. Real strands hold on to each other; without that,
	// hair that once parted around something stays apart, and all of it lies on armor as thin as a single strand.
	struct Neighbours
	{
		static constexpr std::uint32_t kEach = 12;  // at most
		static constexpr std::uint32_t kNone = 0xFFFFFFFF;

		struct Beside  // Neighbour in TressFXSimulation.hlsl
		{
			std::uint32_t strand{ kNone };
			float         scale{ 1 }, shift{ 0 };  // vertex i has vertex i * scale + shift of the other at its side
		};

		// kEach for every strand, the last ones may be none. If one strand has another, that one has it too: were only one of
		// them drawn to the other, hair would flutter on its own.
		std::vector<Beside> beside;
		std::vector<float>  layers;  // for every strand: 0 under all of those around it, 1 on top of them

		[[nodiscard]] static Neighbours Find(std::span<const Vec3> a_strands, std::uint32_t a_vertsPerStrand);
	};
}
