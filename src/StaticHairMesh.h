#pragma once

#include "StaticHairBuffers.h"

#include <cstdint>
#include <memory>

// Static hair in the game: a skinned BSTriShape whose vertices live in its skin partition. Every actor wearing the
// same hair shares that partition, so an actor's hair gets its own copy before it is moved (RaceMenu does the same
// for body morphs).
namespace DynamicHairPhysics::StaticHair
{
	// What the game loaded for a static shape.
	struct Source
	{
		VertexLayout        layout;
		const std::uint8_t* vertices{ nullptr };  // the engine's CPU copy: the mesh as its author made it
		std::uint32_t       skinOffset{ 0 };      // of the skinning inside a vertex
	};

	// Null on success, else why this shape cannot be animated.
	[[nodiscard]] const char* ReadSource(const RE::BSTriShape& a_shape, Source& a_out);

	struct Target;  // one skin partition and the buffers in it

	// One actor's static hair shape. Not thread-safe: MeshUpdater's mutex guards it. Only the main thread gets to
	// the GPU; elsewhere Sync and Write refuse.
	class Mesh
	{
	public:
		using Data = RE::BSDynamicTriShape::DYNAMIC_TRISHAPE_RUNTIME_DATA;

		// Null when ReadSource refuses the shape.
		[[nodiscard]] static std::unique_ptr<Mesh> Open(RE::BSTriShape& a_shape);
		~Mesh();  // takes the pose off

		Mesh(const Mesh&) = delete;
		Mesh& operator=(const Mesh&) = delete;

		// The positions the hair shows, in the form a BSDynamicTriShape keeps them. dynamicData is null once the
		// shape got another mesh: Open it again.
		[[nodiscard]] Data& Live();

		// Catches up with what DHH put on the hair or took off it. False while that is still on its way back from the
		// GPU (a few frames, unless a_wait), or when this hair cannot be animated: do not write then.
		bool Sync(bool a_wait);

		// Puts a pose on the hair (one position per vertex), on this actor's own copy of the mesh. a_dhhFitted: DHH
		// holds the hair under headgear. It will take its buffers out of exactly the partition it put them in (in hood
		// mode only trimmed index buffers, which do not show in the vertices), so that one stays, shared or not.
		bool Write(const Position* a_pose, bool a_dhhFitted);

		// Takes the pose off again: the hair shows what it held before Write, DHH's fit or the authored mesh. Off the
		// main thread this waits for RunPendingRestores.
		void Restore();

		// Goes up each time someone else changed the hair.
		[[nodiscard]] std::uint32_t SwapCount() const;

	private:
		Mesh(RE::BSTriShape& a_shape, const Source& a_source);
		bool MakePrivate();
		bool Fail(const char* a_why);

		RE::NiPointer<RE::BSTriShape>     shape_;
		RE::NiPointer<RE::NiSkinInstance> skin_;
		std::shared_ptr<Target>           target_;
		Data                              live_{};
		bool                              private_{ false };  // the partition is this actor's own copy
		bool                              failed_{ false };
	};

	// Main thread, once per frame before hair is touched.
	void RunPendingRestores();
}
