// Offline tests for the pure half of the Dynamic Helmet Hair companion mode (src/DhhCompatCore.*).

#include "DhhCompatCore.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
	using namespace DynamicHairPhysics::DhhCompat::Core;

	void Require(bool a_cond, const char* a_msg)
	{
		if (!a_cond) {
			throw std::runtime_error(a_msg);
		}
	}

	bool Near(float a_a, float a_b, float a_eps) noexcept
	{
		return std::abs(a_a - a_b) <= a_eps;
	}

	float SmoothStep01(float a_x) noexcept
	{
		const float t = a_x < 0.0f ? 0.0f : (a_x > 1.0f ? 1.0f : a_x);
		return t * t * (3.0f - 2.0f * t);
	}

	// Open-bottom helmet dome: sphere of radius 10 around the skull origin (0,0,0), from z = -3 up to the crown.
	struct TestHelmet
	{
		TriangleBVH           bvh;
		std::vector<Triangle> tris;
		Aabb                  aabb;
		RimProfile            rim;
	};

	TestHelmet MakeHelmetDome()
	{
		constexpr float       kRadius = 10.0f;
		constexpr std::size_t kLon = 48;
		constexpr float       kTwoPi = 6.28318530717958647692f;
		const std::vector<float> ringZ{ -3.0f, -1.5f, 0.0f, 1.5f, 3.0f, 4.5f, 6.0f, 7.5f, 8.5f, 9.3f };

		std::vector<std::vector<Vec3>> rings;
		for (const float z : ringZ) {
			const float          r = std::sqrt(kRadius * kRadius - z * z);
			std::vector<Vec3>    ring;
			for (std::size_t i = 0; i < kLon; ++i) {
				const float a = static_cast<float>(i) * (kTwoPi / static_cast<float>(kLon));
				ring.push_back({ r * std::cos(a), r * std::sin(a), z });
			}
			rings.push_back(std::move(ring));
		}
		const Vec3 pole{ 0.0f, 0.0f, kRadius };

		TestHelmet h;
		Triangle   t;
		for (std::size_t k = 0; k + 1 < rings.size(); ++k) {
			for (std::size_t i = 0; i < kLon; ++i) {
				const std::size_t j = (i + 1) % kLon;
				if (MakeTriangle(rings[k][i], rings[k][j], rings[k + 1][i], t)) {
					h.tris.push_back(t);
				}
				if (MakeTriangle(rings[k][j], rings[k + 1][j], rings[k + 1][i], t)) {
					h.tris.push_back(t);
				}
			}
		}
		for (std::size_t i = 0; i < kLon; ++i) {
			if (MakeTriangle(rings.back()[i], rings.back()[(i + 1) % kLon], pole, t)) {
				h.tris.push_back(t);
			}
		}
		for (const auto& tri : h.tris) {
			h.aabb.Expand(tri.bounds);
		}
		h.bvh.Build(h.tris);
		h.rim = BuildRimProfile(h.bvh, Vec3{ 0.0f, 0.0f, 0.0f }, h.aabb);
		return h;
	}

	// Independent brute-force reference for the BVH.
	bool BruteForceClosest(const std::vector<Triangle>& a_tris, const Vec3& a_orig, const Vec3& a_dir, float a_tMin, float a_tMax, float& a_outT)
	{
		bool  hit = false;
		float best = a_tMax;
		for (const auto& tri : a_tris) {
			const Vec3  e1 = tri.v1 - tri.v0;
			const Vec3  e2 = tri.v2 - tri.v0;
			const Vec3  p = a_dir.Cross(e2);
			const float det = e1.Dot(p);
			if (std::abs(det) < 1e-8f) {
				continue;
			}
			const float inv = 1.0f / det;
			const Vec3  s = a_orig - tri.v0;
			const float u = s.Dot(p) * inv;
			if (u < -1e-5f || u > 1.0f + 1e-5f) {
				continue;
			}
			const Vec3  q = s.Cross(e1);
			const float v = a_dir.Dot(q) * inv;
			if (v < -1e-5f || u + v > 1.0f + 1e-5f) {
				continue;
			}
			const float tt = e2.Dot(q) * inv;
			if (tt > a_tMin && tt < best) {
				best = tt;
				hit = true;
			}
		}
		if (hit) {
			a_outT = best;
		}
		return hit;
	}

	PinParams OpenHelmetParams()
	{
		const DhhSettings defaults;
		return MakePinParams(defaults, Vec3{ 0.0f, 0.0f, 0.0f }, false, false);  // margin 0.45, feather 1.8
	}

	// Off-axis direction into the helmet crown, and the distance to the shell along it.
	Vec3 CrownDir()
	{
		return Vec3{ 0.3f, 0.2f, 1.0f }.Normalized();
	}

	float CrownHitT(const TestHelmet& a_h)
	{
		float t = 0.0f;
		Require(a_h.bvh.IntersectClosest(Vec3{ 0.0f, 0.0f, 0.0f }, CrownDir(), kMinHitDist, 64.0f, t), "crown ray must hit the dome");
		return t;
	}

	// ---------------------------------------------------------------------------------------------
	// Settings
	// ---------------------------------------------------------------------------------------------
	void Test_Dhh_IniParsingMatchesDhhRules()
	{
		const std::string bom = "\xEF\xBB\xBF";
		const std::string text = bom +
			"[General]\r\n"
			"; full-line comment\r\n"
			"bEnabled = off\r\n"
			"bEnableNPCs = 0\r\n"
			"bFollowersOnly = YES\r\n"
			"fMaxNPCDistance = 10\r\n"            // clamps to 256
			"fPushMargin = 9.0\r\n"               // clamps to 5
			"fSMPPushMargin = 1.5x\r\n"           // trailing junk: ignored
			"fRimFeatherHeight = 2.5 ; inline\r\n"
			"fRimSlopeFactor = abc\r\n"           // not a number: ignored
			"iHoodHairMode = 7\r\n"               // clamps to 2
			"fHoodDrapeThresholdZ = -14 # hash comment\r\n"
			"fHoodCutFarBackOffsetY = 5\r\n"      // clamps to 0
			"sForceHideHair =  Foo, BAR ,, baz \r\n"
			"sWigKeywords = Hairpiece\r\n"
			"[Other]\r\n"
			"fHoodCutBottomOffsetZ = -1\r\n";     // wrong section: ignored

		DhhSettings s;
		ParseDhhIni(text, s);
		Require(!s.enabled, "bEnabled=off must parse (BOM on line 1 stripped)");
		Require(!s.enableNPCs, "bEnableNPCs=0 must parse");
		Require(s.followersOnly, "bFollowersOnly=YES must parse");
		Require(s.maxNPCDistance == 256.0f, "fMaxNPCDistance clamps to 256");
		Require(s.pushMargin == 5.0f, "fPushMargin clamps to 5");
		Require(s.smpPushMargin == 1.15f, "fSMPPushMargin with trailing junk keeps the default");
		Require(s.rimFeatherHeight == 2.5f, "inline ';' comment is stripped");
		Require(s.rimSlopeFactor == 1.8f, "non-numeric fRimSlopeFactor keeps the default");
		Require(s.hoodHairMode == 2, "iHoodHairMode clamps to 2");
		Require(s.hoodDrapeThresholdZ == -14.0f, "inline '#' comment is stripped");
		Require(s.hoodCutFarBackOffsetY == 0.0f, "fHoodCutFarBackOffsetY clamps to 0");
		Require(s.hoodCutBottomOffsetZ == -8.0f, "keys outside [General] are ignored");
		Require(s.forceHideTokens == std::vector<std::string>{ "foo", "bar", "baz" }, "comma list is trimmed, lower-cased, empties dropped");
		Require(s.wigKeywordTokens == std::vector<std::string>{ "hairpiece" }, "sWigKeywords parses");

		DhhSettings m;
		ParseDhhMcmIni(
			"[General]\n"
			"bEnabled = false\n"
			"bEnableNPCs = on\n"
			"fPushMargin = 0.1\n"
			"sForceHideHair = x\n",
			m);
		Require(!m.enabled && m.enableNPCs, "MCM INI overrides the toggles");
		Require(m.pushMargin == 0.45f && m.forceHideTokens.empty(), "MCM INI must not touch anything but the toggles");
	}

	void Test_Dhh_TextClassifiers()
	{
		DhhSettings s;
		s.wigKeywordTokens = { "hairpiece" };
		Require(MatchesWigText("Nord WIG (Blonde)", s), "'wig' matches case-insensitively");
		Require(!MatchesWigText("Twig Circlet", s), "'twig' must not count as a wig");
		Require(MatchesWigText("Elven Hairpiece", s), "custom sWigKeywords token matches");
		Require(!MatchesWigText("", s), "empty text is not a wig");

		Require(HasHoodKeyword("Dark Brotherhood Cowl"), "cowl is a hood");
		Require(HasHoodKeyword("armor/mage/MageRobeHood.nif"), "hood in a model path");
		Require(!HasHoodKeyword("Iron Helmet"), "a helmet is not a hood");
		Require(HasHelmetOverrideKeyword("Iron Helmet"), "helmet override keyword");
		Require(HasHelmetOverrideKeyword("Silver Circlet"), "circlet override keyword");

		Require(IsPhysicsBoneName("HDT Hair 01"), "hdt bone is a physics bone");
		Require(IsPhysicsBoneName("Hair_Bone_01"), "non-body bone is a physics bone");
		Require(!IsPhysicsBoneName("NPC Head [Head]"), "head bone is not a physics bone");
		Require(!IsPhysicsBoneName("NPC Neck [Neck]"), "neck bone is not a physics bone");
	}

	// ---------------------------------------------------------------------------------------------
	// Helmet raycast
	// ---------------------------------------------------------------------------------------------
	void Test_Dhh_BvhMatchesBruteForce()
	{
		Triangle degenerate;
		Require(!MakeTriangle(Vec3{ 0, 0, 0 }, Vec3{ 1, 0, 0 }, Vec3{ 2, 0, 0 }, degenerate), "collinear triangle is rejected");

		const auto h = MakeHelmetDome();
		Require(!h.bvh.Empty() && h.bvh.TriangleCount() == h.tris.size(), "BVH holds every triangle");

		float t = 0.0f;
		Require(h.bvh.IntersectClosest(Vec3{ 0, 0, 0 }, CrownDir(), kMinHitDist, 64.0f, t) && t > 9.7f && t < 10.001f,
			"crown ray hits the shell near radius 10");
		Require(!h.bvh.IntersectClosest(Vec3{ 0, 0, 0 }, CrownDir(), kMinHitDist, 5.0f, t), "tMax short of the shell misses");
		Require(!h.bvh.IntersectClosest(Vec3{ 0, 0, 0 }, Vec3{ 0, 0, -1 }, kMinHitDist, 64.0f, t), "straight down leaves through the open bottom");

		std::uint32_t seed = 12345u;
		auto          rnd = [&seed]() {
			seed = seed * 1664525u + 1013904223u;
			return static_cast<float>(seed >> 8) / static_cast<float>(1u << 24) * 2.0f - 1.0f;
		};
		std::size_t hits = 0;
		for (int i = 0; i < 400; ++i) {
			const Vec3 orig{ rnd() * 3.0f, rnd() * 3.0f, rnd() * 4.0f };
			Vec3       dir{ rnd(), rnd(), rnd() };
			if (dir.LengthSq() < 1e-4f) {
				continue;
			}
			dir = dir.Normalized();
			float      tb = 0.0f;
			float      tr = 0.0f;
			const bool hb = h.bvh.IntersectClosest(orig, dir, kMinHitDist, 64.0f, tb);
			const bool hr = BruteForceClosest(h.tris, orig, dir, kMinHitDist, 64.0f, tr);
			Require(hb == hr, "BVH hit/miss must match brute force");
			if (hb) {
				++hits;
				Require(Near(tb, tr, 1e-4f), "BVH closest hit must match brute force");
			}
		}
		Require(hits > 200, "most random rays from inside the dome hit it");
	}

	void Test_Dhh_RimProfileAndOrigin()
	{
		const auto h = MakeHelmetDome();
		Require(h.rim.valid, "open dome has a rim");
		for (std::size_t b = 0; b < RimProfile::kBins; ++b) {
			Require(h.rim.hasRim[b], "every azimuth bin finds the rim");
			Require(h.rim.rimZ[b] >= -3.01f && h.rim.rimZ[b] <= -2.8f, "rim height is the dome's lower edge");
			Require(h.rim.rimT[b] > 9.2f && h.rim.rimT[b] < 9.6f, "rim distance is the lower ring radius");
		}

		Require(!BuildRimProfile(h.bvh, Vec3{ 0, 0, -5 }, h.aabb).valid, "origin below the helmet has no rim");
		Require(!BuildRimProfile(TriangleBVH{}, Vec3{ 0, 0, 0 }, h.aabb).valid, "empty helmet has no rim");

		Require(AzimuthToBin(1.0f, 0.0f) == 0, "+x is bin 0");
		Require(AzimuthToBin(0.0f, 1.0f) == 45, "+y is bin 45");
		Require(AzimuthToBin(-1.0f, 0.0f) == 90, "-x is bin 90");
		Require(AzimuthToBin(0.0f, -1.0f) == 135, "-y is bin 135");
		Require(AzimuthToBin(1.0f, -1e-4f) == 179, "just below +x wraps to the last bin");

		Aabb head;
		head.Expand(Vec3{ -8, -10, -12 });
		head.Expand(Vec3{ 8, 12, 8 });
		const Vec3 o = SkullOriginFromHeadAabb(head);
		Require(Near(o.x, 0.0f, 1e-5f) && Near(o.y, 1.0f, 1e-5f) && Near(o.z, -1.0f, 1e-5f), "skull origin is the head box centre at 55% height");
	}

	// ---------------------------------------------------------------------------------------------
	// Pins
	// ---------------------------------------------------------------------------------------------
	void Test_Dhh_PinParamsFollowDhhSettings()
	{
		DhhSettings s;
		s.pushMargin = 0.3f;
		s.smpPushMargin = 1.4f;
		s.rimFeatherHeight = 2.2f;
		const Vec3 o{ 1.0f, 2.0f, 3.0f };

		const auto open = MakePinParams(s, o, false, false);
		Require(open.activeMargin == 0.3f && open.rimFeatherHeight == 2.2f && !open.hoodMode, "open helmet, regular hair");
		Require(MakePinParams(s, o, false, true).activeMargin == 1.4f, "SMP hair uses fSMPPushMargin");

		const auto hood = MakePinParams(s, o, true, false);
		Require(hood.hoodMode && hood.rimFeatherHeight == 0.0f, "hood mode has no rim feather, like DHH");
		Require(Near(hood.cutBottomZ, 3.0f - 8.0f, 1e-5f) && Near(hood.cutBackY, 2.0f - 1.5f, 1e-5f) &&
		            Near(hood.cutBackZ, 3.0f - 1.5f, 1e-5f) && Near(hood.cutFarBackY, 2.0f - 6.0f, 1e-5f),
			"hood cut planes are the origin plus DHH's offsets");
	}

	void Test_Dhh_PinsHoldDhhFitAndFreeTheRest()
	{
		const auto  h = MakeHelmetDome();
		const auto  p = OpenHelmetParams();
		const Vec3  dir = CrownDir();
		const float tHit = CrownHitT(h);

		const std::vector<Vec3> rest{
			dir * (tHit + 1.0f),                 // 0: poked through the helmet
			Vec3{ 1.0f, 1.0f, 4.375f },          // 1: DHH nudged it by 0.375
			Vec3{ 1.0f, -1.0f, 3.0f },           // 2: untouched, well inside
			Vec3{ 8.0f, 0.0f, -4.0f },           // 3: just below the rim
			Vec3{ 8.0f, 0.0f, -20.0f },          // 4: far below the rim
			Vec3{ -1.0f, 1.0f, 2.001f }          // 5: moved less than DHH's placement epsilon
		};
		const std::vector<Vec3> fitted{
			dir * (tHit - p.activeMargin),       // DHH puts a pushed vertex exactly at (hit - margin)
			Vec3{ 1.0f, 1.0f, 4.0f },
			rest[2],
			rest[3],
			rest[4],
			Vec3{ -1.0f, 1.0f, 2.0f }
		};

		const auto r = ComputeHeadgearPins(h.bvh, h.rim, h.aabb, p, rest, fitted);
		Require(r.pins.size() == fitted.size(), "one pin per vertex");
		Require(r.pins[0] == 1.0f, "hair at the helmet surface keeps DHH's position");
		Require(Near(r.pins[1], 0.5f, 1e-3f), "half a full push holds half");
		Require(r.pins[2] == 0.0f, "untouched hair inside the helmet simulates freely");
		Require(r.pins[3] > 0.7f && r.pins[3] < 0.95f, "hair just below the rim leaves the helmet gradually");
		Require(r.pins[4] == 0.0f, "hair far below the rim simulates freely");
		Require(r.pins[5] == 0.0f, "sub-epsilon motion does not count as DHH placement");
		Require(r.dhhPlacedVerts == 2, "two vertices were placed by DHH");
		Require(r.fullyPinnedVerts == 1, "only the surface vertex is fully held");
		Require(r.hasSentinel && r.sentinelIndex == 0, "the largest push is DHH's sentinel");
		Require(r.rimMinZ >= -3.01f && r.rimMinZ <= -2.8f, "rim min height comes from the rim profile");
	}

	void Test_Dhh_SentinelAlwaysPinned()
	{
		const auto h = MakeHelmetDome();
		const auto p = OpenHelmetParams();

		const std::vector<Vec3> fitted{ Vec3{ 1.0f, 1.0f, 4.0f }, Vec3{ 1.0f, -1.0f, 3.0f } };
		const std::vector<Vec3> rest{ fitted[0] + Vec3{ 0.0f, 0.0f, 0.3f }, fitted[1] + Vec3{ 0.0f, 0.0f, 0.1f } };

		const auto r = ComputeHeadgearPins(h.bvh, h.rim, h.aabb, p, rest, fitted);
		Require(r.hasSentinel && r.sentinelIndex == 0, "largest push is the sentinel");
		Require(r.pins[0] == 1.0f, "the sentinel is held even when its push is small");
		Require(Near(r.pins[1], SmoothStep01(0.1f / kFullPinDisplacement), 1e-4f), "smaller pushes hold proportionally");
		Require(r.fullyPinnedVerts == 1, "only the sentinel is fully held");
	}

	// DHH 1.4.0 puts its whole fit back when the first, middle or last vertex is more than 0.001 off it.
	void Test_Dhh_WatchedVerticesAreHeldWithoutSpikes()
	{
		const auto h = MakeHelmetDome();
		// A sheet of hair far below the helmet, 0.5 units between vertices, and one vertex DHH pushed: its sentinel.
		constexpr int     kColumns = 21;
		constexpr int     kRows = 61;
		std::vector<Vec3> rest;
		for (int r = 0; r < kRows; ++r) {
			for (int c = 0; c < kColumns; ++c) {
				rest.push_back({ static_cast<float>(c - kColumns / 2) * 0.5f, -9.0f, -15.0f - static_cast<float>(r) * 0.5f });
			}
		}
		const std::size_t sentinel = 5;
		std::vector<Vec3> fitted = rest;
		fitted[sentinel].y += 0.4f;
		const std::size_t n = rest.size();

		DhhSettings settings;
		const auto  older = ComputeHeadgearPins(h.bvh, h.rim, h.aabb, MakePinParams(settings, {}, false, false), rest, fitted);
		Require(older.pins[0] == 0.0f && older.pins[n / 2] == 0.0f && older.pins[n - 1] == 0.0f, "before 1.4.0 DHH watches only its sentinel");

		settings.watchesFixedVertices = true;
		const auto params = MakePinParams(settings, {}, false, false);
		auto       r = ComputeHeadgearPins(h.bvh, h.rim, h.aabb, params, rest, fitted);
		Require(WatchedVertices(n) == std::array<std::size_t, 3>{ 0, n / 2, n - 1 }, "the vertices DHH checks");
		Require(r.sentinelIndex == sentinel && r.pins[sentinel] == 1.0f, "its sentinel stays held");
		std::size_t freeVerts = 0;
		for (std::size_t v = 0; v < n; ++v) {
			float nearest = 1000.0f;
			for (const auto w : WatchedVertices(n)) {
				Require(r.pins[w] == 1.0f, "a watched vertex is held fully");
				nearest = (std::min)(nearest, (fitted[v] - fitted[w]).Length());
			}
			Require(nearest < kWatchedFadeRadius || v == sentinel || r.pins[v] == 0.0f, "hair away from them swings freely");
			freeVerts += r.pins[v] == 0.0f ? 1 : 0;
			const bool isEdge = v % kColumns + 1 < kColumns && v != sentinel && v + 1 != sentinel;
			Require(!isEdge || std::abs(r.pins[v] - r.pins[v + 1]) < 0.25f, "the hold fades from vertex to vertex");
		}
		Require(freeVerts > n / 2, "most of the hair stays free");

		// DHP's own smoothing of the fit must not move them either.
		const auto               before = fitted;
		std::vector<MeshEdgeRef> edges;
		for (std::uint32_t v = 0; v + 1 < static_cast<std::uint32_t>(kColumns); ++v) {
			edges.push_back({ v, v + 1, 0.1f });
		}
		(void)RefineHeadgearFit({}, {}, params, rest, edges, false, {}, {}, fitted, r);
		Require((fitted[1] - before[1]).Length() > 0.0f, "the test needs hair beside a watched vertex to be smoothed");
		for (const auto w : WatchedVertices(n)) {
			Require(fitted[w].x == before[w].x && fitted[w].y == before[w].y && fitted[w].z == before[w].z, "a watched vertex keeps DHH's exact position");
		}
		Require(ComputeHeadgearPins(h.bvh, h.rim, h.aabb, params, {}, {}).pins.empty(), "a hair without vertices is no trouble");
	}

	// What a big armor's collar pushes through the helmet from inside goes back to where DHH would have put it.
	void Test_Dhh_HelmetKeepsLooseHairInside()
	{
		const auto       h = MakeHelmetDome();
		const float      tHit = CrownHitT(h);
		const HelmetWall wall{ std::make_shared<const TriangleBVH>(h.bvh), {}, 0.45f };

		Require(Near(wall.Room(CrownDir() * (tHit - 2.0f)), 2.0f, 1e-3f), "the room left inside is the way to the helmet");
		Require(wall.Room(CrownDir() * (tHit + 1.0f)) < 0.0f, "hair outside is not inside");
		Require(wall.Room({ 0.0f, -8.0f, -20.0f }) < 0.0f, "hair below the helmet is not inside either");

		Vec3 through = CrownDir() * (tHit + 3.0f);
		wall.Keep(through);
		Require((through - CrownDir() * (tHit - 0.45f)).Length() < 1e-3f, "hair pushed through goes back inside, as far as DHH puts it");
		Vec3 near = CrownDir() * (tHit - 0.2f);
		wall.Keep(near);
		Require((near - CrownDir() * (tHit - 0.45f)).Length() < 1e-3f, "hair keeps its distance from the helmet");
		for (const Vec3 untouched : { CrownDir() * (tHit - 1.0f), Vec3{ 0.0f, -8.0f, -20.0f }, Vec3{} }) {
			Vec3 at = untouched;
			wall.Keep(at);
			Require(at.x == untouched.x && at.y == untouched.y && at.z == untouched.z, "hair with room, and hair below the helmet, stays where it is");
		}
		Vec3 bare = through;
		HelmetWall{}.Keep(bare);
		Require(bare.x == through.x && HelmetWall{}.Room(through) < 0.0f, "no helmet holds nothing");
	}

	void Test_Dhh_UnknownRestLocksFeatherBand()
	{
		const auto  h = MakeHelmetDome();
		const auto  p = OpenHelmetParams();
		const float tHit = CrownHitT(h);

		const std::vector<Vec3> fitted{
			CrownDir() * (tHit - p.activeMargin),
			Vec3{ 8.0f, 0.0f, -4.0f },   // inside DHH's feather band (dz <= 1.8)
			Vec3{ 8.0f, 0.0f, -20.0f },
			Vec3{ 1.0f, 1.0f, 4.0f }
		};
		const auto r = ComputeHeadgearPins(h.bvh, h.rim, h.aabb, p, {}, fitted);
		Require(r.pins[0] == 1.0f, "surface contact is found from the fitted pose alone");
		Require(r.pins[1] == 1.0f, "without the rest pose DHH's feather band is locked");
		Require(r.pins[2] == 0.0f, "hair far below the rim stays free");
		Require(r.pins[3] == 0.0f, "hair well inside the helmet stays free");
		Require(!r.hasSentinel && r.dhhPlacedVerts == 0, "no sentinel or placement without a rest pose");
	}

	void Test_Dhh_SurfaceSlackEscalation()
	{
		const auto  h = MakeHelmetDome();
		auto        p = OpenHelmetParams();
		const float tHit = CrownHitT(h);

		// 0.3 units further inside than DHH's own placement.
		const std::vector<Vec3> fitted{ CrownDir() * (tHit - p.activeMargin - 0.3f) };

		p.surfaceSlack = 0.05f;
		Require(ComputeHeadgearPins(h.bvh, h.rim, h.aabb, p, {}, fitted).pins[0] == 0.0f, "default slack leaves it free");
		p.surfaceSlack = 0.6f;
		Require(ComputeHeadgearPins(h.bvh, h.rim, h.aabb, p, {}, fitted).pins[0] == 1.0f, "escalated slack holds it");
	}

	void Test_Dhh_HoodModeTrimAndFalloff()
	{
		const auto        h = MakeHelmetDome();
		const DhhSettings defaults;
		const auto        p = MakePinParams(defaults, Vec3{ 0.0f, 0.0f, 0.0f }, true, true);

		Require(IsHoodTrimmed(Vec3{ 0, 0, -10 }, p), "below the bottom cut is trimmed");
		Require(IsHoodTrimmed(Vec3{ 0, -7, 0 }, p), "behind the far-back cut is trimmed");
		Require(IsHoodTrimmed(Vec3{ 0, -2, -2 }, p), "low and behind the back cut is trimmed");
		Require(!IsHoodTrimmed(Vec3{ 0, -2, 0 }, p), "behind the back cut but above it is visible");
		Require(!IsHoodTrimmed(Vec3{ 0, 3, -7 }, p), "front hair above the bottom cut is visible");

		const std::vector<Vec3> fitted{
			Vec3{ 0, 0, -10 },
			Vec3{ 0, -7, 0 },
			Vec3{ 0, -2, -2 },
			Vec3{ 0, 3, -7 },   // 1 unit above the bottom cut
			Vec3{ 0, 3, -2 }    // far from every cut
		};
		const auto r = ComputeHeadgearPins(h.bvh, h.rim, h.aabb, p, {}, fitted);
		Require(r.pins[0] == 1.0f && r.pins[1] == 1.0f && r.pins[2] == 1.0f, "trimmed hair is locked");
		Require(Near(r.pins[3], 1.0f - SmoothStep01(1.0f / 2.5f), 1e-4f), "visible hair fades out over 2.5 units from the cut");
		Require(r.pins[4] == 0.0f, "visible hair away from the cuts is free");
		Require(Near(r.rimMinZ, h.aabb.min.z, 1e-5f), "hood mode ignores the rim profile");
	}

	// ---------------------------------------------------------------------------------------------
	// Hand-off helpers
	// ---------------------------------------------------------------------------------------------
	void Test_Dhh_HashAndDelta()
	{
		std::vector<float> a{ 1.0f, 2.0f, 3.0f, 0.0f, 4.0f, 5.0f, 6.0f, 0.0f };
		std::vector<float> b = a;
		Require(HashPositions(a.data(), 2) == HashPositions(b.data(), 2), "equal buffers hash equal");
		b[3] = 99.0f;
		Require(HashPositions(a.data(), 2) == HashPositions(b.data(), 2), "the w lane is ignored");
		b[6] = 6.5f;
		Require(HashPositions(a.data(), 2) != HashPositions(b.data(), 2), "a position change changes the hash");

		Require(Near(MaxPositionDelta(a.data(), b.data(), 2), 0.5f, 1e-6f), "max delta is the largest xyz distance");
		Require(MaxPositionDelta(a.data(), a.data(), 2) == 0.0f, "identical buffers have no delta");
		Require(MaxPositionDelta(nullptr, a.data(), 2) == (std::numeric_limits<float>::max)(), "null buffer is an infinite delta");
		b[0] = std::numeric_limits<float>::quiet_NaN();
		Require(MaxPositionDelta(a.data(), b.data(), 2) == (std::numeric_limits<float>::max)(), "NaN is an infinite delta");
	}

	void Test_Dhh_SettleTracker()
	{
		SettleTracker s;
		Require(!s.Active() && !s.Ready(10.0, 0.0, 0.0), "idle tracker is never ready");
		s.Observe(0.0, 1);
		Require(!s.Active(), "observing while idle does nothing");

		s.Begin(0.0);
		Require(s.Active() && !s.Ready(5.0, 0.6, 0.25), "not ready before any hash was observed");
		s.Observe(0.1, 111);
		Require(!s.Ready(0.4, 0.6, 0.25), "minimum wait not reached");
		s.Observe(0.7, 111);
		Require(s.Ready(0.7, 0.6, 0.25), "ready once the hash held for the settle time after the minimum wait");
		s.Observe(0.8, 222);
		Require(!s.Ready(0.9, 0.6, 0.25), "a new write restarts the settle timer");
		Require(s.Ready(1.05, 0.6, 0.25), "ready again once the new content settles");
		Require(Near(static_cast<float>(s.Elapsed(1.5)), 1.5f, 1e-6f), "elapsed counts from Begin");

		s.Reset();
		Require(!s.Active() && !s.Ready(2.0, 0.0, 0.0) && s.Elapsed(2.0) == 0.0, "reset tracker is idle");
	}

	void Test_Dhh_InwardDeformationAndPristineResolve()
	{
		const Vec3              skullOrigin{ 0.0f, 1.5f, 3.0f };
		const std::vector<Vec3> pristine{
			{ 0.0f, 1.5f, 13.0f },   // crown above skull origin
			{ 0.0f, -9.5f, 4.0f },   // upper back of head
			{ 0.0f, 10.5f, 5.0f },   // forehead
			{ 9.0f, 1.5f, -2.0f },   // side below skull origin (horizontal DHH ray)
			{ -9.0f, 1.5f, -2.0f },  // opposite side below skull origin
			{ 0.0f, -10.0f, -18.0f } // untouched lower back strand
		};
		// DHH pushes crown/sides inward toward the capsule axis and leaves lower strands alone
		const std::vector<Vec3> dhhFit{
			{ 0.0f, 1.5f, 10.5f },
			{ 0.0f, -7.5f, 3.8f },
			{ 0.0f, 8.5f, 4.6f },
			{ 7.2f, 1.5f, -2.0f },
			{ -7.2f, 1.5f, -2.0f },
			{ 0.0f, -10.0f, -18.0f }
		};
		const std::vector<Vec3> gravitySag{
			{ 0.0f, 1.5f, 13.0f },
			{ 0.0f, -9.5f, 4.0f },
			{ 0.0f, 10.5f, 5.0f },
			{ 9.0f, 1.5f, -4.0f },
			{ -9.0f, 1.5f, -4.0f },
			{ 0.0f, -10.0f, -21.0f }
		};

		Require(IsInwardDeformation(pristine, dhhFit, skullOrigin),
			"DHH inward helmet push must be recognized as inward deformation");
		Require(!IsInwardDeformation(dhhFit, pristine, skullOrigin),
			"Reversed (fitted -> pristine) must not look like an inward deformation");
		Require(!IsInwardDeformation(pristine, pristine, skullOrigin),
			"Identical poses have no inward deformation");
		Require(!IsInwardDeformation(pristine, gravitySag, skullOrigin),
			"Downward gravity sag below skull origin must not look like a DHH inward fit");

		std::vector<Vec3> withNan = dhhFit;
		withNan[0].x = std::numeric_limits<float>::quiet_NaN();
		Require(!IsInwardDeformation(pristine, withNan, skullOrigin),
			"Non-finite vertex must fail inward deformation check");

		// 1. Save loaded with helmet, DSH captured AFTER DHH fit, per-frame reset gives pristine at Update & fit at render
		Require(
			DecidePristineAfterYield(true, false, true, false, true, true, false, true) ==
				PristineResolveAction::kRecaptureFromUpdate,
			"Captured DHH fit with per-frame pristine reset must recapture from Update");

		// 2. Save loaded with helmet, DSH captured BEFORE DHH fit, per-frame reset keeps pristine at Update & fit at render
		Require(
			DecidePristineAfterYield(true, false, true, true, false, true, true, true) ==
				PristineResolveAction::kConfirmExisting,
			"Captured pristine before DHH fit on per-frame reset setup must confirm existing capture");

		// 3. Helmet swapped before first write (original was old fit, Update is pristine, render is new fit)
		Require(
			DecidePristineAfterYield(true, false, true, true, true, true, false, true) ==
				PristineResolveAction::kRecaptureFromUpdate,
			"Mismatched original with pristine Update and inward rendered fit must recapture instead of confirming old fit");

		// 4. Non-reset setup: captured before DHH fit, then DHH writes fit to both Update and render
		Require(
			DecidePristineAfterYield(true, false, true, true, true, false, false, false) ==
				PristineResolveAction::kConfirmExisting,
			"Non-reset setup where DHH changed mesh after pristine capture must confirm existing capture");

		// 5. Non-reset setup: captured after DHH fit (Update == render == baseline)
		Require(
			DecidePristineAfterYield(true, false, true, false, false, false, true, false) ==
				PristineResolveAction::kStayUntrusted,
			"Non-reset setup captured after DHH fit must stay untrusted until helmet is removed");

		// 6. Unexplained non-inward difference between Update and render must not trust or recapture
		Require(
			DecidePristineAfterYield(true, false, true, false, true, true, false, false) ==
				PristineResolveAction::kStayUntrusted,
			"Non-inward delta between Update and render must stay untrusted");

		// 7. Helmet removed after DHH/game restored the hair (even if DSH previously wrote)
		Require(
			DecidePristineAfterYield(false, true, true, true, true, false, false, false) ==
				PristineResolveAction::kRecaptureFromUpdate,
			"Helmet removal with restored Update buffer must recapture pristine");

		// 8. Helmet removed while DSH previously wrote and nothing restored the buffer yet
		Require(
			DecidePristineAfterYield(false, true, false, false, false, false, false, false) ==
				PristineResolveAction::kStayUntrusted,
			"Helmet removal without buffer change after prior DSH write must not recapture DSH's own frame");
	}

	// Builds a cylindrical+dome helmet mesh around a_origin with optional cutouts via a predicate
	// a_keepQuad(azDegFrontZero, zMid) where azDegFrontZero = 0 at +Y (front), +/-90 at +/-X, +/-180 at -Y.
	template <class Pred>
	std::pair<TriangleBVH, Aabb> MakeHelmetWithCutouts(const Vec3& a_origin, float a_radius, Pred&& a_keepQuad)
	{
		constexpr int         kAz = 72;
		constexpr int         kZ = 24;
		constexpr float       kZMin = -2.0f;
		constexpr float       kZMax = 11.0f;
		constexpr float       kPi = 3.14159265358979323846f;
		std::vector<Triangle> tris;
		Aabb                  box;

		auto pt = [&](int ia, int iz) -> Vec3 {
			const float ang = static_cast<float>(ia) * (2.0f * kPi / static_cast<float>(kAz));
			const float z = kZMin + (static_cast<float>(iz) / static_cast<float>(kZ)) * (kZMax - kZMin);
			float       r = a_radius;
			if (z > a_origin.z) {
				const float dz = z - a_origin.z;
				const float domeR = (std::max)(a_radius, kZMax - a_origin.z + 0.5f);
				const float t = std::clamp(dz / domeR, 0.0f, 0.98f);
				r = a_radius * std::sqrt((std::max)(0.04f, 1.0f - t * t));
			}
			return { a_origin.x + r * std::cos(ang), a_origin.y + r * std::sin(ang), z };
		};

		for (int iz = 0; iz < kZ; ++iz) {
			const float zMid = kZMin + ((static_cast<float>(iz) + 0.5f) / static_cast<float>(kZ)) * (kZMax - kZMin);
			for (int ia = 0; ia < kAz; ++ia) {
				const float angMid = (static_cast<float>(ia) + 0.5f) * (360.0f / static_cast<float>(kAz));
				// Convert math angle (90 deg = +Y front) to signed angle from +Y in [-180..+180]
				float fromFront = angMid - 90.0f;
				if (fromFront > 180.0f) fromFront -= 360.0f;
				if (fromFront < -180.0f) fromFront += 360.0f;
				if (!a_keepQuad(fromFront, zMid)) {
					continue;
				}
				const Vec3 p00 = pt(ia, iz);
				const Vec3 p10 = pt((ia + 1) % kAz, iz);
				const Vec3 p11 = pt((ia + 1) % kAz, iz + 1);
				const Vec3 p01 = pt(ia, iz + 1);
				Triangle   t1{}, t2{};
				if (MakeTriangle(p00, p10, p11, t1)) {
					box.Expand(t1.bounds);
					tris.push_back(t1);
				}
				if (MakeTriangle(p00, p11, p01, t2)) {
					box.Expand(t2.bounds);
					tris.push_back(t2);
				}
			}
		}
		TriangleBVH bvh;
		bvh.Build(std::move(tris));
		return { std::move(bvh), box };
	}

	void Test_Dhh_EnclosedEyeCutoutTuckedWhileOpenFaceUntouched()
	{
		const Vec3 origin{ 0.0f, 3.0f, 1.5f };

		// 1. Iron-Helmet-like mesh: solid dome + noseguard (|az| < 12 deg) + cheekguards (z < 2.2) + eye holes (12 < |az| < 48, 2.2 <= z <= 5.5)
		auto [ironBvh, ironAabb] = MakeHelmetWithCutouts(origin, 7.2f, [](float a_frontAz, float a_z) {
			if (a_z >= 2.2f && a_z <= 5.5f && std::abs(a_frontAz) > 12.0f && std::abs(a_frontAz) < 48.0f) {
				return false;  // open eye cutouts!
			}
			return true;
		});
		const RimProfile ironRim = BuildRimProfile(ironBvh, origin, ironAabb);
		const CutoutGrid ironGrid = BuildCutoutGrid(ironBvh, origin, ironAabb);
		Require(ironGrid.valid && ironGrid.cutoutCellCount > 0u, "Iron-style helmet eye holes must be detected as enclosed cutouts");

		// Vert 0: crown sentinel pushed 3.0u by DHH
		// Vert 1: bang vertex protruding outside right eye cutout (az=+30 deg from +Y, z=3.8, dist=9.0 > shell ~7.0)
		// Vert 2: bang vertex protruding outside left eye cutout (az=-30 deg from +Y, z=3.8, dist=9.0)
		// Vert 3: loose tip well below helmet rim (z=-10)
		const std::vector<Vec3> rest{
			{ 0.0f, 3.0f, 10.5f },
			{ 4.3f, 3.0f + 7.45f, 3.8f },
			{ -4.3f, 3.0f + 7.45f, 3.8f },
			{ 0.0f, -6.5f, -10.0f }
		};
		std::vector<Vec3> fitted = rest;
		fitted[0] = { 0.0f, 3.0f, 7.5f };  // DHH pushed sentinel by 3.0u

		DhhSettings s;
		const PinParams params = MakePinParams(s, origin, false, false);
		PinResult       pins = ComputeHeadgearPins(ironBvh, ironRim, ironAabb, params, rest, fitted);
		Require(pins.hasSentinel && pins.sentinelIndex == 0u, "Crown vertex must be detected as DHH sentinel");
		Require(pins.pins[1] < 0.1f && pins.pins[2] < 0.1f, "Before refinement, eye-cutout leakers are unpinned");

		const Vec3               sentinelBefore = fitted[0];
		const FitRefinementStats ref = RefineHeadgearFit(
			ironGrid, ironBvh, params, rest, {}, true, { 0.0f, 2.5f, 5.0f }, { 6.5f, 7.0f, 6.0f }, fitted, pins);
		Require(ref.cutoutTuckedVerts == 2u, "Both eye-cutout leakers must be tucked inside the interpolated helmet shell");
		Require((fitted[0] - sentinelBefore).Length() == 0.0f, "DHH sentinel must remain bit-exact untouched");
		Require(pins.pins[1] >= 0.999f && pins.pins[2] >= 0.999f, "Tucked eye-cutout vertices must be pinned so physics keeps them inside");
		Require((fitted[1] - origin).Length() < 7.0f, "Right eye-cutout hair must be pulled behind the helmet shell");
		Require((fitted[2] - origin).Length() < 7.0f, "Left eye-cutout hair must be pulled behind the helmet shell");
		Require((fitted[3] - rest[3]).Length() < 1e-5f, "Loose hair well below rim must stay untouched");

		// 2. Open-face cap mesh: wide 140 deg open front below z=6.2 (no noseguard, no cheekguard below face)
		auto [capBvh, capAabb] = MakeHelmetWithCutouts(origin, 7.2f, [](float a_frontAz, float a_z) {
			if (a_z < 6.2f && std::abs(a_frontAz) < 70.0f) {
				return false;  // wide open face
			}
			return true;
		});
		const RimProfile capRim = BuildRimProfile(capBvh, origin, capAabb);
		const CutoutGrid capGrid = BuildCutoutGrid(capBvh, origin, capAabb);
		std::vector<Vec3> capFitted = rest;
		capFitted[0] = { 0.0f, 3.0f, 7.5f };
		PinResult capPins = ComputeHeadgearPins(capBvh, capRim, capAabb, params, rest, capFitted);
		const FitRefinementStats capRef = RefineHeadgearFit(
			capGrid, capBvh, params, rest, {}, true, { 0.0f, 2.5f, 5.0f }, { 6.5f, 7.0f, 6.0f }, capFitted, capPins);
		Require(capRef.cutoutTuckedVerts == 0u, "Wide open-face cap must NOT tuck front-face bangs");
		Require((capFitted[1] - rest[1]).Length() < 1e-5f && (capFitted[2] - rest[2]).Length() < 1e-5f,
			"Front bangs under an open-face cap must remain untouched");
	}

	void Test_Dhh_GeodesicFitRefinementEliminatesBoundarySpikesWithoutMovingSentinel()
	{
		const Vec3 origin{ 0.0f, 3.0f, 1.5f };
		// Build a 10-vertex hair strip hanging downward near a helmet strap/rim cliff:
		// vert 0: deep crown sentinel pushed 5.5u inward
		// vert 1..9: vertical strip at (x=9.0, y=3.0, z=0.0..-9.0), where DHH smashed vert 1 inward by 4.0u
		// (like BB Gray Wolf Cap's dangling strap!) while vert 2..9 were completely untouched -> 16x spike!
		std::vector<Vec3> rest;
		rest.push_back({ 0.0f, 3.0f, 12.0f }); // 0: sentinel
		for (int i = 0; i < 9; ++i) {
			rest.push_back({ 9.0f, 3.0f, 0.0f - static_cast<float>(i) * 1.0f });
		}
		std::vector<MeshEdgeRef> edges;
		for (std::uint32_t i = 1; i + 1 < rest.size(); ++i) {
			edges.push_back({ i, i + 1, (rest[i + 1] - rest[i]).Length() });
		}

		std::vector<Vec3> fitted = rest;
		fitted[0] = { 0.0f, 3.0f, 6.5f };      // 5.5u inward sentinel
		fitted[1] = { 5.0f, 3.0f, 0.0f };      // 4.0u inward sharp cliff next to untouched vert 2 (9.0, 3.0, -1.0)!

		const float beforeEdge12 = (fitted[2] - fitted[1]).Length();
		Require(beforeEdge12 > 4.0f, "Test setup must have a >4x boundary spike before geodesic refinement");

		DhhSettings  s;
		PinParams    params = MakePinParams(s, origin, false, false);
		TriangleBVH  emptyBvh;
		RimProfile   emptyRim;
		CutoutGrid   emptyGrid;
		Aabb         dummyBox{ { -10.0f, -10.0f, -4.0f }, { 10.0f, 10.0f, 12.0f } };
		PinResult    pins = ComputeHeadgearPins(emptyBvh, emptyRim, dummyBox, params, rest, fitted);
		Require(pins.hasSentinel && pins.sentinelIndex == 0u, "Crown vertex must be sentinel");

		const Vec3               sentinelBefore = fitted[0];
		const FitRefinementStats ref = RefineHeadgearFit(
			emptyGrid, emptyBvh, params, rest, edges, false, {}, {}, fitted, pins);
		Require(ref.smoothedVerts > 0u, "Geodesic smoothing must feather adjacent vertices across a sharp DHH cliff");
		Require((fitted[0] - sentinelBefore).Length() == 0.0f, "Sentinel vertex must never move during geodesic refinement");

		// Verify every edge along the strip is smoothly feathered (<= 1.35x) and NO vertex moved outward!
		for (const auto& e : edges) {
			const float len = (fitted[e.v] - fitted[e.u]).Length();
			Require(len <= e.restLen * 1.35f, "Geodesic refinement must cap edge stretch smoothly across DHH boundary cliffs");
		}
		for (std::size_t i = 0; i < rest.size(); ++i) {
			const Vec3  ro{ origin.x, origin.y, (std::min)(origin.z, rest[i].z) };
			const float rRest = (rest[i] - ro).Length();
			const float rFit = (fitted[i] - ro).Length();
			Require(rFit <= rRest + 1e-4f, "Geodesic refinement must strictly move inward (never outward through helmet)");
		}
	}
}

int RunDhhCompatTests()
{
	struct TestCase
	{
		const char* name;
		void (*fn)();
	};

	const std::vector<TestCase> tests{
		{ "Dhh_IniParsingMatchesDhhRules", Test_Dhh_IniParsingMatchesDhhRules },
		{ "Dhh_TextClassifiers", Test_Dhh_TextClassifiers },
		{ "Dhh_BvhMatchesBruteForce", Test_Dhh_BvhMatchesBruteForce },
		{ "Dhh_RimProfileAndOrigin", Test_Dhh_RimProfileAndOrigin },
		{ "Dhh_PinParamsFollowDhhSettings", Test_Dhh_PinParamsFollowDhhSettings },
		{ "Dhh_PinsHoldDhhFitAndFreeTheRest", Test_Dhh_PinsHoldDhhFitAndFreeTheRest },
		{ "Dhh_SentinelAlwaysPinned", Test_Dhh_SentinelAlwaysPinned },
		{ "Dhh_WatchedVerticesAreHeldWithoutSpikes", Test_Dhh_WatchedVerticesAreHeldWithoutSpikes },
		{ "Dhh_HelmetKeepsLooseHairInside", Test_Dhh_HelmetKeepsLooseHairInside },
		{ "Dhh_UnknownRestLocksFeatherBand", Test_Dhh_UnknownRestLocksFeatherBand },
		{ "Dhh_SurfaceSlackEscalation", Test_Dhh_SurfaceSlackEscalation },
		{ "Dhh_HoodModeTrimAndFalloff", Test_Dhh_HoodModeTrimAndFalloff },
		{ "Dhh_HashAndDelta", Test_Dhh_HashAndDelta },
		{ "Dhh_SettleTracker", Test_Dhh_SettleTracker },
		{ "Dhh_InwardDeformationAndPristineResolve", Test_Dhh_InwardDeformationAndPristineResolve },
		{ "Dhh_EnclosedEyeCutoutTuckedWhileOpenFaceUntouched", Test_Dhh_EnclosedEyeCutoutTuckedWhileOpenFaceUntouched },
		{ "Dhh_GeodesicFitRefinementEliminatesBoundarySpikesWithoutMovingSentinel", Test_Dhh_GeodesicFitRefinementEliminatesBoundarySpikesWithoutMovingSentinel }
	};

	int failed = 0;
	for (const auto& t : tests) {
		try {
			t.fn();
			std::printf("[PASS] %s\n", t.name);
		} catch (const std::exception& ex) {
			std::printf("[FAIL] %s: %s\n", t.name, ex.what());
			++failed;
		}
	}

	std::printf("\nDhhCompat Summary: %zu/%zu passed\n", tests.size() - static_cast<std::size_t>(failed), tests.size());
	return failed;
}
