#pragma once

#include "MeshSkinner.h"
#include "StrandTracer.h"

#include <array>
#include <memory>
#include <span>
#include <vector>

namespace DynamicHairPhysics::Strands
{
	using KindPhysics = std::array<Physics, kStrandKinds>;  // one for each StrandKind

	// One actor's hair on the graphics card: the strands that were found in its meshes, and the meshes that hang on them.
	class MovingHair
	{
	public:
		// One mesh of it as it rests on this head. The same ones, in the same order, that the strands were found in.
		struct Resting
		{
			std::span<const Math::Vec3> positions;  // in head-bone space
			std::span<const float>      held;       // 0..1 for each: how firmly headgear holds it. None: there is no headgear
		};

		// a_margin: units the mesh keeps from the body; a_collision has the strands'. Only uses the device, so any thread will do.
		// Throws GpuError.
		MovingHair(std::shared_ptr<const Gpu> a_gpu, std::shared_ptr<const TracedHair> a_traced, std::span<const Resting> a_meshes, const KindPhysics& a_physics, const Collision& a_collision, float a_margin);

		// Without restarting the hair.
		void SetPhysics(const KindPhysics& a_physics);

		[[nodiscard]] const TracedHair& Traced() const { return *traced_; }
		[[nodiscard]] StrandInstance&   Strands() { return *strands_; }
		[[nodiscard]] MeshSkinner&      Meshes() { return *meshes_; }

	private:
		std::shared_ptr<const TracedHair> traced_;
		std::vector<StrandKind>           kinds_;  // of each part of the model
		std::unique_ptr<StrandInstance>   strands_;
		std::unique_ptr<MeshSkinner>      meshes_;
	};
}
