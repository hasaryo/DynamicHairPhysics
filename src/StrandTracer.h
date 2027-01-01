#pragma once

#include "HairAnalyzer.h"
#include "strands/VectorMath.h"

#include <array>
#include <cstdint>
#include <span>
#include <vector>

// Finds the strands in a hair made of polygons: along every lock the way its texture runs, from the head to the tip. And on which of
// them each vertex hangs. For the "AMD TressFX" physics mode, which moves up to a few hundred strands where this mod's own solver moves a
// few guides. No game types and no graphics card in here, so the offline tests cover it.
namespace DynamicHairPhysics::Strands
{
	// Strands of a kind move alike.
	enum class StrandKind : std::uint8_t
	{
		kLong,
		kShort,  // of a hairstyle that is short as a whole
		kStub,   // a short lock, in any of them
		kBangs,
		kCrest,  // stands off the head
		kRope,   // a braid or a tail: one strand moves all of it
		kCount
	};
	inline constexpr std::size_t kStrandKinds = static_cast<std::size_t>(StrandKind::kCount);

	// One mesh of a hair, as it rests: in head-bone space.
	struct TraceMesh
	{
		std::span<const Math::Vec3>        positions;
		std::span<const Vec2>              uv;  // one for each, or none: then the mesh hangs on the analyzer's guides
		std::span<const std::uint32_t>     triangles;
		const Analysis::AnalyzedHairAsset* asset{ nullptr };  // what stays with the head, what is a braid or a fringe
	};

	// The head under the hair, about.
	struct TraceHead
	{
		Math::Vec3 center{ 0.0f, 2.5f, 5.2f };
		Math::Vec3 radii{ 6.3f, 7.5f, 6.2f };
	};

	struct TraceOptions
	{
		std::uint32_t most{ 1000 };   // strands, as far as there is room for them
		float         apart{ 0.12f };  // units between the strands of a lock, at least
	};

	struct TracedHair
	{
		static constexpr std::size_t kEach = 8;  // strands a vertex hangs on, at most

		// A place on the meshes: it goes where its vertices go. They are counted through all meshes.
		struct Spot
		{
			std::array<std::uint32_t, 4> vertex{};
			std::array<float, 4>         share{};
			Vec3                         offset;
		};
		struct Hold
		{
			std::uint32_t strand{ 0 };
			float         at{ 0 };      // in points from its root
			float         weight{ 0 };  // all of a vertex's come to 1
		};
		// Vertices in the same place of a mesh move as one.
		struct Place
		{
			std::uint32_t           vertex{ 0 };  // one of them, counted through all meshes
			std::array<Hold, kEach> on;           // the strongest first. On none it stays with the head
		};
		struct Moved
		{
			std::uint32_t vertex{ 0 };  // of the mesh
			std::uint32_t place{ 0 };
		};

		std::uint32_t                           pointsPerStrand{ 0 };
		std::array<std::uint32_t, kStrandKinds> strands{};  // of each kind, one kind after the other
		std::vector<Spot>                       spots;      // of every point, strand after strand, root to tip
		std::vector<float>                      loose;      // the same: 0..1, how freely it moves. Below 0 it goes with the head exactly
		std::vector<Vec2>                       varied;     // of every strand: how it differs from the others, twice -1..1. Those of a lock differ less
		std::vector<std::uint32_t>              firstVertex;  // of each mesh, for Spot
		std::vector<Place>                      places;       // those that move first, then what they are tied to that does not
		std::uint32_t                           moving{ 0 };  // so many of them
		std::vector<std::array<std::uint32_t, 2>> edges;      // of the meshes, between places. At least one of them moves
		std::vector<std::vector<Moved>>         moved;        // of each mesh: the vertices that do not just go along with the head
		std::uint32_t                           locks{ 0 };   // for the log: pieces of mesh the strands were found in,
		std::uint32_t                           joined{ 0 };  // strands that begin in the air and grow out of others,
		std::uint32_t                           freed{ 0 };   // locks that hang, though the analyzer had them stay with the head,
		std::vector<Vec3>                       ties;         // places where hair is tied together,
		float                                   apart{ 0 };   // and how far strands of a lock are from each other

		[[nodiscard]] std::uint32_t StrandCount() const { return pointsPerStrand ? static_cast<std::uint32_t>(spots.size() / pointsPerStrand) : 0; }
		[[nodiscard]] StrandKind    KindOf(std::uint32_t a_strand) const;

		// Where the points are when the vertices of the meshes are there: at rest, or under headgear.
		[[nodiscard]] std::vector<Vec3> Points(std::span<const std::span<const Math::Vec3>> a_meshes) const;
	};

	[[nodiscard]] TracedHair TraceStrands(std::span<const TraceMesh> a_meshes, const TraceHead& a_head, const TraceOptions& a_options = {});

	// A place on a strand, given in points from its root.
	[[nodiscard]] Vec3 Along(const Vec3* a_strand, std::uint32_t a_points, float a_at);
}
