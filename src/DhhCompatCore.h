#pragma once

// Pure (game-independent) half of the Dynamic Helmet Hair companion mode.
//
// Dynamic Helmet Hair (DHH) is used unmodified. DHP never talks to it: it mirrors DHH's settings and its
// helmet raycast so it can tell which hair vertices DHH placed under the headgear, keeps those exactly where
// DHH put them (so DHH's per-frame sentinel check never fires) and simulates the rest.
//
// Everything here is ported from Dynamic Helmet Hair 1.3.4 (src/Settings.cpp, src/HairSolver.cpp,
// Copyright (C) 2026 hasaryo, GPL-3.0-or-later) and must stay in step with it.
// Compared with 1.4.0: it watches three more vertices of each hair (WatchedVertices) and fits again when the mesh of the
// worn helmet changes. Its experimental iCircletMode (off by default), which fits hair to circlets, is not mirrored yet.

#include "MathTypes.h"

#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace DynamicHairPhysics::DhhCompat::Core
{
	using Math::Vec3;

	// ---------------------------------------------------------------------------------------------
	// DHH settings mirror (Data/SKSE/Plugins/DynamicHelmetHair.ini + Data/MCM/Settings/DynamicHelmetHair.ini)
	// ---------------------------------------------------------------------------------------------
	struct DhhSettings
	{
		bool         enabled{ true };
		bool         enableNPCs{ true };
		bool         followersOnly{ false };
		float        maxNPCDistance{ 2048.0f };
		float        pushMargin{ 0.45f };
		float        smpPushMargin{ 1.15f };
		float        rimFeatherHeight{ 1.8f };
		float        rimSlopeFactor{ 1.8f };
		std::int32_t hoodHairMode{ 1 };
		float        hoodDrapeThresholdZ{ -12.0f };
		float        hoodCutBottomOffsetZ{ -8.0f };
		float        hoodCutBackOffsetY{ -1.5f };
		float        hoodCutBackOffsetZ{ -1.5f };
		float        hoodCutFarBackOffsetY{ -6.0f };

		bool watchesFixedVertices{ false };  // not a setting: DHH 1.4.0 and later (see WatchedVertices)

		std::vector<std::string> forceHideTokens;  // lower-case
		std::vector<std::string> forceShowTokens;  // lower-case
		std::vector<std::string> wigKeywordTokens; // lower-case
	};

	// Parses DHH's main INI ([General] section only, same keys, clamps and comment rules as DHH).
	void ParseDhhIni(std::string_view a_text, DhhSettings& a_inOut);

	// Parses DHH's MCM Helper INI: only bEnabled / bEnableNPCs / bFollowersOnly override the main INI.
	void ParseDhhMcmIni(std::string_view a_text, DhhSettings& a_inOut);

	[[nodiscard]] std::vector<std::string> ParseCommaList(std::string_view a_val);
	[[nodiscard]] bool                     ContainsToken(std::string_view a_haystack, const std::vector<std::string>& a_lowerTokens);
	[[nodiscard]] bool                     ContainsCaseInsensitive(std::string_view a_haystack, std::string_view a_needle);

	// DHH's wig text test: "wig" but not "twig", or one of the custom sWigKeywords tokens.
	[[nodiscard]] bool MatchesWigText(std::string_view a_text, const DhhSettings& a_settings);

	// DHH's hood keyword tests (name / editor ID / model path).
	[[nodiscard]] bool HasHoodKeyword(std::string_view a_text);
	[[nodiscard]] bool HasHelmetOverrideKeyword(std::string_view a_text);

	// DHH's SMP physics-bone name test.
	[[nodiscard]] bool IsPhysicsBoneName(std::string_view a_name);

	// ---------------------------------------------------------------------------------------------
	// Helmet raycast (DHH HelmetBVH, head-bone space)
	// ---------------------------------------------------------------------------------------------
	inline constexpr float kMinRayDist = 1.0f;
	inline constexpr float kMinHitDist = 1.5f;
	inline constexpr float kMinRadius = 2.0f;

	struct Aabb
	{
		Vec3 min{ (std::numeric_limits<float>::max)(), (std::numeric_limits<float>::max)(), (std::numeric_limits<float>::max)() };
		Vec3 max{ (std::numeric_limits<float>::lowest)(), (std::numeric_limits<float>::lowest)(), (std::numeric_limits<float>::lowest)() };

		void Expand(const Vec3& a_p) noexcept;
		void Expand(const Aabb& a_other) noexcept;

		[[nodiscard]] bool IsValid() const noexcept { return min.x <= max.x && min.y <= max.y && min.z <= max.z; }
		[[nodiscard]] Vec3 Centroid() const noexcept { return (min + max) * 0.5f; }
	};

	struct Triangle
	{
		Vec3 v0;
		Vec3 v1;
		Vec3 v2;
		Vec3 centroid;
		Aabb bounds;
	};

	// Returns false for degenerate triangles (same rule as DHH).
	[[nodiscard]] bool MakeTriangle(const Vec3& a_p0, const Vec3& a_p1, const Vec3& a_p2, Triangle& a_out) noexcept;

	class TriangleBVH
	{
	public:
		void Build(std::vector<Triangle> a_tris);

		[[nodiscard]] bool        Empty() const noexcept { return _nodes.empty(); }
		[[nodiscard]] std::size_t TriangleCount() const noexcept { return _tris.size(); }

		[[nodiscard]] bool IntersectClosest(const Vec3& a_orig, const Vec3& a_dir, float a_tMin, float a_tMax, float& a_outT) const noexcept;

	private:
		struct Node
		{
			Aabb          bounds;
			std::uint32_t leftFirst{ 0 };
			std::uint32_t triCount{ 0 };
		};

		void BuildRecursive(std::uint32_t a_nodeIdx, std::uint32_t a_first, std::uint32_t a_count);

		std::vector<Triangle> _tris;
		std::vector<Node>     _nodes;
	};

	// The inner side of the helmet hair is worn under. The physics push hair around inside it, and a big armor's collar
	// pushes hair at the nape right through its back, so what DHH left inside is kept inside.
	struct HelmetWall
	{
		std::shared_ptr<const TriangleBVH> helmet;
		Vec3                               origin{};         // of DHH's rays
		float                              margin{ 0.45f };  // how far inside DHH puts hair

		// How far a_pos is from the helmet along DHH's ray. Negative when it is outside, or when there is no helmet that way.
		[[nodiscard]] float Room(const Vec3& a_pos) const noexcept;
		// Moves a_ioPos back inside as DHH would.
		void Keep(Vec3& a_ioPos) const noexcept;
	};

	struct RimProfile
	{
		static constexpr std::size_t kBins = 180;
		std::array<float, kBins>     rimZ{};
		std::array<float, kBins>     rimT{};
		std::array<bool, kBins>      hasRim{};
		bool                         valid{ false };
	};

	[[nodiscard]] std::size_t AzimuthToBin(float a_dx, float a_dy) noexcept;
	[[nodiscard]] RimProfile  BuildRimProfile(const TriangleBVH& a_helmet, const Vec3& a_origin, const Aabb& a_helmetAabb);

	// 2D capsule-axis helmet shell profile matching DHH's ray geometry (horizontal below origin.z,
	// spherical elevation above origin.z). Identifies enclosed cutouts (eye holes, visor slits, dome pinholes)
	// while leaving wide open-face caps/hoods untouched.
	struct CutoutGrid
	{
		static constexpr std::size_t kAzBins = 72;  // 5 deg per bin
		static constexpr std::size_t kLoRows = 12;  // horizontal slices below origin.z
		static constexpr std::size_t kHiRows = 16;  // spherical elevation slices above origin.z (0..85 deg)
		static constexpr std::size_t kRows = kLoRows + kHiRows;

		bool  valid{ false };
		Vec3  origin{};
		float zMin{ 0.0f };
		float zLoSpan{ 1.0f };
		float maxElevRad{ 1.48352986f };  // 85 deg
		// > 0 when cell (r, a) is an enclosed cutout with interpolated inner shell distance along DHH's ray; 0 otherwise.
		std::array<float, kRows * kAzBins> cutoutT{};
		std::uint32_t                      cutoutCellCount{ 0 };
	};

	[[nodiscard]] CutoutGrid BuildCutoutGrid(const TriangleBVH& a_helmet, const Vec3& a_origin, const Aabb& a_helmetAabb);
	[[nodiscard]] bool       SampleCutoutT(const CutoutGrid& a_grid, const Vec3& a_headPos, float& a_outShellT) noexcept;

	struct MeshEdgeRef
	{
		std::uint32_t u{ 0 };
		std::uint32_t v{ 0 };
		float         restLen{ 0.0f };
	};

	struct FitRefinementStats
	{
		std::uint32_t cutoutTuckedVerts{ 0 };
		std::uint32_t smoothedVerts{ 0 };
	};

	// DHH's skull origin from the face mesh's head-bone-space bounds.
	[[nodiscard]] Vec3 SkullOriginFromHeadAabb(const Aabb& a_headAabb) noexcept;

	// ---------------------------------------------------------------------------------------------
	// Headgear pins
	// ---------------------------------------------------------------------------------------------

	// DHH 1.4.0 and later put their whole fit back whenever the first, middle or last vertex of a hair is more than a
	// thousandth of a unit off it, as well as the sentinel (HairBaseTracking.h, CheckedVertices).
	[[nodiscard]] std::array<std::size_t, 3> WatchedVertices(std::size_t a_vertexCount) noexcept;

	// Hair this close to a watched vertex is held with it, and up to the second distance less and less: a single held
	// vertex in moving hair would show as a spike.
	inline constexpr float kWatchedHoldRadius = 0.75f;
	inline constexpr float kWatchedFadeRadius = 5.0f;

	struct PinParams
	{
		Vec3  origin{};
		bool  hoodMode{ false };
		float activeMargin{ 0.45f };
		float rimFeatherHeight{ 1.8f };  // 0 in hood mode, like DHH
		float cutBottomZ{ -100.0f };
		float cutBackY{ -100.0f };
		float cutBackZ{ -100.0f };
		float cutFarBackY{ -100.0f };
		// How far past (distance + margin) a helmet hit still counts as "at the surface". DHH puts a pushed
		// vertex exactly at (hit - margin); the companion raises this when DHH keeps re-applying its fit.
		float surfaceSlack{ 0.05f };
		bool  holdWatched{ false };  // DHH watches WatchedVertices too
	};

	[[nodiscard]] PinParams MakePinParams(
		const DhhSettings& a_settings,
		const Vec3&        a_origin,
		bool               a_hoodMode,
		bool               a_isSmpHair) noexcept;

	struct PinResult
	{
		std::vector<float> pins;  // [0..1] per vertex, 1 = keep exactly at DHH's fitted position
		std::uint32_t      dhhPlacedVerts{ 0 };
		std::uint32_t      fullyPinnedVerts{ 0 };
		float              rimMinZ{ -100.0f };
		bool               hasSentinel{ false };  // DHH's sentinel (its largest push) is known and pinned
		std::uint32_t      sentinelIndex{ 0 };
	};

	// A vertex DHH moved by more than this (head-space units) is one DHH placed.
	inline constexpr float kDhhPlacedEpsilon = 0.002f;

	// A vertex DHH pushed at least this far (head-space units) is held fully at DHH's position; smaller pushes
	// (DHH's rim feathering) hold proportionally less and are simulated around DHH's fitted rest.
	inline constexpr float kFullPinDisplacement = 0.75f;

	// a_restHead: hair positions before DHH's fit, when known (empty otherwise).
	// a_fittedHead: hair positions as DHH left them (what DHP will keep as rest).
	// Pins are 1 for hair at/through the helmet surface and for DHH's sentinel; other hair DHH pushed holds in
	// proportion to the push. Hood mode also pins what DHH's index-buffer trim hides and fades out near the cuts;
	// open helmets fade out below the rim.
	[[nodiscard]] PinResult ComputeHeadgearPins(
		const TriangleBVH&       a_helmet,
		const RimProfile&        a_rim,
		const Aabb&              a_helmetAabb,
		const PinParams&         a_params,
		const std::vector<Vec3>& a_restHead,
		const std::vector<Vec3>& a_fittedHead);

	// Sentinel-safe post-fit refinement in head-bone space:
	//  1) Tucks hair leaking through enclosed eye cutouts / visor slits / dome pinholes behind the interpolated shell.
	//  2) Runs inward-only geodesic 1-Lipschitz smoothing along mesh edges (when a_restHead is known) to eliminate
	//     sharp DHH boundary/strap/crest spikes without ever moving any vertex outward or moving DHH's sentinel.
	FitRefinementStats RefineHeadgearFit(
		const CutoutGrid&               a_cutouts,
		const TriangleBVH&              a_helmet,
		const PinParams&                a_params,
		const std::vector<Vec3>&        a_restHead,
		const std::vector<MeshEdgeRef>& a_edges,
		bool                            a_hasHeadEllipsoid,
		const Vec3&                     a_headCenter,
		const Vec3&                     a_headRadii,
		std::vector<Vec3>&              a_ioFittedHead,
		PinResult&                      a_ioPins);

	// DHH hides a hair vertex in Hood Mode when it lies below/behind the cut planes.
	[[nodiscard]] bool IsHoodTrimmed(const Vec3& a_head, const PinParams& a_params) noexcept;

	// ---------------------------------------------------------------------------------------------
	// Hand-off helpers
	// ---------------------------------------------------------------------------------------------

	// FNV-1a over the xyz bit patterns of a float4-per-vertex buffer (the .w lane is ignored).
	[[nodiscard]] std::uint64_t HashPositions(const float* a_vec4, std::uint32_t a_vertexCount) noexcept;

	// Largest per-vertex xyz distance between two float4 buffers.
	[[nodiscard]] float MaxPositionDelta(const float* a_lhsVec4, const float* a_rhsVec4, std::uint32_t a_vertexCount) noexcept;

	// True when a_deformedHead is predominantly an inward push of a_baseHead toward DHH's skull axis
	// (spherical above a_skullOrigin.z, horizontal below it), distinguishing DHH's fit from a pristine
	// reset or general physics motion.
	[[nodiscard]] bool IsInwardDeformation(
		const std::vector<Vec3>& a_baseHead,
		const std::vector<Vec3>& a_deformedHead,
		const Vec3&              a_skullOrigin) noexcept;

	enum class PristineResolveAction : std::uint8_t
	{
		kStayUntrusted,
		kConfirmExisting,
		kRecaptureFromUpdate
	};

	// Decides how to resolve an unconfirmed capture after yielding to DHH, accounting for setups where
	// the game resets dynamicData to the untouched hair during Update and DHH re-applies its fit at render.
	[[nodiscard]] PristineResolveAction DecidePristineAfterYield(
		bool a_dhhFitted,
		bool a_everWritten,
		bool a_hasRendered,
		bool a_renderedChangedFromBaseline,
		bool a_updateChangedFromBaseline,
		bool a_updateDiffersFromRendered,
		bool a_updateMatchesOriginal,
		bool a_updateToRenderedIsInward) noexcept;

	// Waits for the other writer to settle: ready once a_minWait has passed since Begin() and the content
	// hash has not changed for a_settle. Times are in seconds from any monotonic clock.
	class SettleTracker
	{
	public:
		void Begin(double a_now) noexcept;
		void Observe(double a_now, std::uint64_t a_hash) noexcept;

		[[nodiscard]] bool Active() const noexcept { return _active; }
		[[nodiscard]] bool Ready(double a_now, double a_minWait, double a_settle) const noexcept;
		[[nodiscard]] double Elapsed(double a_now) const noexcept { return _active ? (a_now - _start) : 0.0; }

		void Reset() noexcept { _active = false; }

	private:
		bool          _active{ false };
		bool          _hasHash{ false };
		double        _start{ 0.0 };
		double        _lastChange{ 0.0 };
		std::uint64_t _hash{ 0 };
	};
}
