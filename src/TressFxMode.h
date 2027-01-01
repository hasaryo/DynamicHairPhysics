#pragma once

#include "HairAnalyzer.h"
#include "PhysicsSolver.h"
#include "StrandTracer.h"

#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

// The "AMD TressFX" physics mode: strands along every lock of the hair, simulated on the graphics card with this mod's copy of
// StrandHair's TressFX physics, move its vertices in place of this mod's own solver and its guides. Which hair, what headgear does to
// it and writing the mesh stay where they are. It is there for those who have StrandHair installed.
namespace DynamicHairPhysics::TressFx
{
	enum class Availability
	{
		kNoStrandHair,
		kNoGraphics,  // this graphics card cannot do it
		kAvailable
	};
	// Main thread only, as everything here but the destructor.
	[[nodiscard]] Availability GetAvailability();

	// Chosen in the settings, and available.
	[[nodiscard]] bool IsActive();

	// Moves what was asked for in this frame. Once a frame, after all of Hair::Step(), also when the mode is off: what is not needed
	// any more goes here. a_paused: the game stands still, so nobody asked.
	void RunFrame(bool a_paused);

	// What that costs the graphics card, in milliseconds a frame. 0: not known.
	[[nodiscard]] double GraphicsTime();

	// Whether strands have this actor's hair now and keep it out of what they wear: another mod that does the latter has nothing left
	// to do there. Any thread.
	[[nodiscard]] bool KeepsOutOfArmor(RE::FormID a_actor);

	// The meshes of a hair on someone's head, in head-bone space.
	struct Look
	{
		struct Mesh
		{
			std::vector<Math::Vec3>                            rest;
			std::vector<Strands::Vec2>                         texture;  // empty: not known
			std::vector<std::uint32_t>                         triangles;
			std::shared_ptr<const Analysis::AnalyzedHairAsset> asset;
			// Under headgear that Dynamic Helmet Hair fitted it to: where its vertices are, and how firmly the headgear holds them (0..1).
			std::vector<Math::Vec3> fitted;
			std::vector<float>      held;
		};
		std::string        name;
		std::vector<Mesh>  meshes;  // also those that stay still
		Strands::TraceHead head;
	};

	// Where the vertices are now.
	struct Placed
	{
		const Strands::TracedHair*     hair;    // which ones: TracedHair::moved
		std::span<const Strands::Vec4> places;  // in head-bone space, until the next Hair::Step()
		float                          share;   // 0..1: how far they have taken over from this mod's own solver
		float                          change;  // units the farthest has moved since Hair::Written()
	};

	// One hair of one actor.
	class Hair
	{
	public:
		Hair() = default;
		~Hair() { Stop(); }
		Hair(Hair&&) noexcept = default;
		Hair& operator=(Hair&& a_other) noexcept;

		struct Wearer
		{
			RE::NiPointer<RE::BSTriShape>              hair;    // the mesh it is known by
			std::vector<RE::NiPointer<RE::BSTriShape>> meshes;  // all of them
			RE::NiPointer<RE::NiAVObject>              head, chest;
			bool                                       player{ false };
		};
		// What it looks like. Nothing happens when it looked like that before.
		void Wear(Wearer a_wearer, Look a_look);

		struct Motion
		{
			const Physics::SolverConfig& settings;
			bool                         shortMoves;  // whether short hair moves at all
			float                        seconds;     // of the game since the last one
			float                        distance;    // from the player, 0 for the player
		};
		// In place of the own solver's step. Nothing when that has to go on: strands are being made or are not there for this one.
		[[nodiscard]] std::optional<Placed> Step(const Motion& a_motion);
		// What Step() returned is on the mesh. Or false: something else is.
		void Written(bool a_is = true);
		// From how it rests, as if it was just put on.
		void Restart();
		// For good. Any thread.
		void Stop();

		struct State;

	private:
		std::shared_ptr<State> _state;
	};
}
