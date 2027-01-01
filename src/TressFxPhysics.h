#pragma once

#include "PhysicsSolver.h"
#include "strands/MovingHair.h"

#include <algorithm>

// This mod's settings in the numbers of the "AMD TressFX" physics mode. What its defaults come to makes the strands swing as far as
// those that StrandHair's authoring tool makes of the same vanilla hairs, measured side by side.
namespace DynamicHairPhysics::TressFx
{
	// a_shortMoves: whether short hair is to move at all.
	[[nodiscard]] inline Strands::Physics PhysicsFor(Strands::StrandKind a_kind, const Physics::SolverConfig& a_cfg, bool a_shortMoves = true) noexcept
	{
		using Kind = Strands::StrandKind;
		Strands::Physics loose;
		loose.stiffness = 0.16f;
		loose.keepOffFace = 0.8f;
		loose.variety = 1.0f;
		auto out = loose;
		if (a_kind == Kind::kStub) {
			out.stiffness = 0.3f;
			out.rootHold = 0.35f;
			out.rootRange = 0.4f;
			out.shock = 0.7f;
			out.bounce = 0.2f;
		} else if (a_kind == Kind::kBangs) {
			out.stiffness = 0.35f;
			out.rootHold = 0.55f;
			out.rootRange = 0.6f;
			out.shock = 0.75f;
			out.bounce = 0.2f;
			out.keepOffFace = 0.0f;
		} else if (a_kind == Kind::kCrest) {
			out.stiffness = 0.7f;
			out.rootHold = 0.85f;
			out.rootRange = 0.7f;
			out.shock = 0.9f;
			out.bounce = 0.1f;
			out.shapePasses = 2;
			out.keepOffFace = 0.0f;
			out.variety = 0.0f;
		} else if (a_kind == Kind::kRope) {
			out.stiffness = 0.35f;
			out.rootHold = 0.5f;
			out.rootRange = 0.12f;
			out.shock = 0.45f;
			out.variety = 0.0f;  // the locks of a braid stay together
		}

		// 0 holds the style, 1 is as it is, 2 moves like long hair: as in this mod's own solver.
		const bool  isShort = a_kind != Kind::kLong && a_kind != Kind::kRope;
		const float motion = !isShort ? 1.0f : !a_shortMoves ? 0.0f : std::clamp(a_kind == Kind::kBangs ? a_cfg.bangMotion : a_cfg.shortHairMotion, 0.0f, 2.0f);
		const auto  mix = [motion](float a_held, float a_own, float a_loose) { return motion < 1.0f ? std::lerp(a_held, a_own, motion) : std::lerp(a_own, a_loose, motion - 1.0f); };
		out.stiffness = mix(0.95f, out.stiffness, loose.stiffness);
		out.rootHold = mix(1.0f, out.rootHold, loose.rootHold);
		out.rootRange = mix(1.0f, out.rootRange, loose.rootRange);
		out.shock = mix(1.0f, out.shock, loose.shock);
		out.bounce = mix(0.0f, out.bounce, loose.bounce);

		out.stiffness = std::clamp(out.stiffness * (isShort ? a_cfg.shortHairStiffness / 0.82f : a_cfg.stiffness / 0.55f), 0.0f, 1.0f);
		out.shock = std::clamp(1.0f - (1.0f - out.shock) * (a_cfg.inertiaScale / 0.85f), 0.0f, 1.0f);
		out.damping = std::clamp(out.damping * (a_cfg.damping / 0.5f), 0.0f, 1.0f);
		out.weight = std::clamp(a_cfg.gravity / 380.0f, 0.0f, 5.0f);
		out.cohesion = std::clamp(out.cohesion * (a_cfg.bundleStiffness / 0.5f), 0.0f, 1.0f);
		return out;
	}

	[[nodiscard]] inline Strands::KindPhysics PhysicsForAll(const Physics::SolverConfig& a_cfg, bool a_shortMoves = true) noexcept
	{
		Strands::KindPhysics out;
		for (std::size_t kind = 0; kind < out.size(); ++kind) {
			out[kind] = PhysicsFor(static_cast<Strands::StrandKind>(kind), a_cfg, a_shortMoves);
		}
		return out;
	}

	// Units strands and the mesh around them keep from the body. More than StrandHair has: the polygons of a mesh are wide, and pass
	// through the edges of armor where their corners do not. With half of it 3 to 5 times as much hair did.
	[[nodiscard]] inline Strands::Collision CollisionFor(const Physics::SolverConfig& a_cfg) noexcept
	{
		Strands::Collision out;
		out.margin = 0.7f * std::clamp(a_cfg.collisionMargin / 0.4f, 0.25f, 3.0f);
		return out;
	}
	[[nodiscard]] inline float MeshMarginFor(const Physics::SolverConfig& a_cfg) noexcept
	{
		return 0.7f * std::clamp(a_cfg.collisionMargin / 0.4f, 0.25f, 3.0f);
	}

	// Units/s^2 of a breeze that sways hair about as much as this mod's idle sway does.
	[[nodiscard]] inline float BreezeFor(const Physics::SolverConfig& a_cfg) noexcept
	{
		return 40.0f * std::clamp(a_cfg.idleMotion, 0.0f, 2.0f);
	}
}
