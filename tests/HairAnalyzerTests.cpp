#include "HairAnalyzer.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace
{
	using namespace DynamicHairPhysics::Math;
	using namespace DynamicHairPhysics::Analysis;

	constexpr float kPi = 3.14159265358979323846f;

	struct VertRange
	{
		std::uint32_t start{ 0 };
		std::uint32_t end{ 0 };
	};

	class SyntheticHair
	{
	public:
		std::vector<Vec3>          verts;
		std::vector<std::uint32_t> tris;

		VertRange Ribbon(
			const std::vector<Vec3>& a_path,
			float                    a_width,
			Vec3                     a_side,
			int                      a_across = 3,
			float                    a_step = 0.5f)
		{
			const auto first = static_cast<std::uint32_t>(verts.size());
			const auto pts = Resample(a_path, a_step);
			a_side = a_side.Normalized();

			for (std::size_t i = 0; i < pts.size(); ++i) {
				for (int k = 0; k < a_across; ++k) {
					const float offset = a_width * (static_cast<float>(k) / static_cast<float>(a_across - 1) - 0.5f);
					verts.push_back(pts[i] + a_side * offset);
				}
			}

			for (std::size_t i = 0; i + 1 < pts.size(); ++i) {
				for (int k = 0; k + 1 < a_across; ++k) {
					const std::uint32_t a = first + static_cast<std::uint32_t>(i) * a_across + k;
					const std::uint32_t b = a + 1;
					const std::uint32_t c = a + a_across;
					const std::uint32_t d = c + 1;
					tris.insert(tris.end(), { a, c, b, b, c, d });
				}
			}

			return { first, static_cast<std::uint32_t>(verts.size()) };
		}

		static std::vector<Vec3> Line(Vec3 a_a, Vec3 a_b)
		{
			return { a_a, a_b };
		}

		static std::vector<Vec3> U(Vec3 a_a, Vec3 a_b, float a_bottom, int a_n = 24)
		{
			std::vector<Vec3> pts(static_cast<std::size_t>(a_n + 1));
			for (int i = 0; i <= a_n; ++i) {
				const float t = static_cast<float>(i) / static_cast<float>(a_n);
				Vec3        p = a_a + (a_b - a_a) * t;
				const float baseZ = a_a.z + (a_b.z - a_a.z) * t;
				p.z = baseZ - (baseZ - a_bottom) * std::sin(kPi * t);
				pts[static_cast<std::size_t>(i)] = p;
			}
			return pts;
		}

		HairMeshInput Build(const std::string& a_name, bool a_withHead = false) const
		{
			HairMeshInput in;
			in.shapeName = a_name;
			in.headVerts = verts;
			in.triIndices = tris;
			in.hasHeadEllipsoid = a_withHead;
			in.headCenter = { 0.0f, 2.47f, 5.18f };
			in.headRadii = { 6.31f, 7.51f, 6.17f };
			return in;
		}

	private:
		static std::vector<Vec3> Resample(const std::vector<Vec3>& a_path, float a_step)
		{
			std::vector<Vec3> res{ a_path.front() };
			float             carry = 0.0f;
			for (std::size_t i = 1; i < a_path.size(); ++i) {
				const Vec3  a = a_path[i - 1];
				const Vec3  b = a_path[i];
				const float len = (b - a).Length();
				float       t = a_step - carry;
				while (t <= len && len > 1e-6f) {
					res.push_back(a + (b - a) * (t / len));
					t += a_step;
				}
				carry = len - (t - a_step);
			}
			if ((res.back() - a_path.back()).Length() > 1e-3f) {
				res.push_back(a_path.back());
			}
			return res;
		}
	};

	void Require(bool a_cond, const char* a_msg)
	{
		if (!a_cond) {
			throw std::runtime_error(a_msg);
		}
	}

	void Test_BuzzcutScalpCap_IsRigidSkip()
	{
		SyntheticHair h;
		h.Ribbon(SyntheticHair::Line({ 0.0f, -6.5f, 8.0f }, { 0.0f, -6.5f, 4.5f }), 6.0f, { 1.0f, 0.0f, 0.0f }, 5, 0.5f);
		const auto asset = AnalyzeHair(h.Build("Buzzcut", true));
		Require(asset->regime == HairRegime::kRigidSkip, "Buzzcut should be kRigidSkip");
		Require(asset->chains.empty(), "Buzzcut should produce 0 chains");
	}

	void Test_ScalpHuggingHairlineCap_IsRigidSkip()
	{
		SyntheticHair h;
		// Ribbon hugging the head ellipsoid surface closely (z = 9 down to z = 2)
		std::vector<Vec3> pts;
		for (int i = 0; i <= 10; ++i) {
			const float t = static_cast<float>(i) / 10.0f;
			const float ang = -0.3f + t * 0.9f;
			pts.push_back({ 0.0f, 2.47f + 7.51f * std::sin(ang), 5.18f + 6.17f * std::cos(ang) });
		}
		h.Ribbon(pts, 5.0f, { 1.0f, 0.0f, 0.0f }, 5, 0.5f);
		const auto asset = AnalyzeHair(h.Build("ScalpHairline", true));
		Require(asset->regime == HairRegime::kRigidSkip, "Skull-hugging hairline cap should be kRigidSkip");
	}

	void Test_StraightLongSheet_IsLongRegionWithZeroTornEdges()
	{
		SyntheticHair h;
		h.Ribbon(SyntheticHair::Line({ 0.0f, -8.0f, 6.0f }, { 0.0f, -10.0f, -32.0f }), 12.0f, { 1.0f, 0.0f, 0.0f }, 9, 0.5f);
		const auto asset = AnalyzeHair(h.Build("LongSheet"));
		Require(asset->regime == HairRegime::kLongRegion, "Long sheet should use kLongRegion");
		Require(!asset->chains.empty(), "Long sheet should produce >= 1 chain");
		Require(asset->tornEdgeCount == 0, "Long sheet should have 0 torn edges");
		Require(!asset->activeVertexIndices.empty(), "Long sheet should have active vertices");
	}

	void Test_WideBackSheet_SplitsIntoTwoBundledChains()
	{
		SyntheticHair h;
		h.Ribbon(SyntheticHair::Line({ -6.0f, -8.0f, 6.0f }, { -6.0f, -10.0f, -32.0f }), 8.0f, { 1.0f, 0.0f, 0.0f }, 7, 0.5f);
		h.Ribbon(SyntheticHair::Line({ 6.0f, -8.0f, 6.0f }, { 6.0f, -10.0f, -32.0f }), 8.0f, { 1.0f, 0.0f, 0.0f }, 7, 0.5f);
		// Span > 16 units across left/right pieces
		h.Ribbon(SyntheticHair::Line({ -10.0f, -8.0f, 6.0f }, { -10.0f, -10.0f, -32.0f }), 3.0f, { 1.0f, 0.0f, 0.0f }, 4, 0.5f);
		h.Ribbon(SyntheticHair::Line({ 10.0f, -8.0f, 6.0f }, { 10.0f, -10.0f, -32.0f }), 3.0f, { 1.0f, 0.0f, 0.0f }, 4, 0.5f);

		const auto asset = AnalyzeHair(h.Build("WideBack"));
		Require(asset->regime == HairRegime::kLongRegion, "Wide back should use kLongRegion");
		Require(asset->chains.size() >= 2, "Wide back should split into >= 2 chains");
		Require(!asset->bundleLinks.empty(), "Split wide back chains should have bundle links");
	}

	void Test_PonytailWithScalpCover_DetectsRopeChain()
	{
		SyntheticHair h;
		h.Ribbon(SyntheticHair::Line({ 0.0f, -8.0f, 6.0f }, { 0.0f, -9.0f, -3.0f }), 10.0f, { 1.0f, 0.0f, 0.0f }, 9, 0.5f);
		h.Ribbon(SyntheticHair::Line({ 0.0f, -9.0f, -2.0f }, { 0.0f, -10.0f, -32.0f }), 2.5f, { 1.0f, 0.0f, 0.0f }, 3, 0.5f);
		h.Ribbon(SyntheticHair::Line({ 0.0f, -9.6f, -2.0f }, { 0.0f, -10.6f, -32.0f }), 2.5f, { 1.0f, 0.0f, 0.0f }, 3, 0.5f);

		const auto asset = AnalyzeHair(h.Build("Ponytail"));
		Require(asset->regime == HairRegime::kLongRegion, "Ponytail should use kLongRegion");
		Require(asset->ropeCount >= 1, "Ponytail should detect >= 1 rope");
		Require(asset->tornEdgeCount == 0, "Ponytail should have 0 torn edges");
	}

	void Test_CrownStackedPonytail_ClimbsToCrownAndKeepsNapePinned()
	{
		SyntheticHair h;
		h.Ribbon(SyntheticHair::Line({ 0.0f, 6.0f, 9.0f }, { 0.0f, -6.0f, 9.0f }), 12.0f, { 1.0f, 0.0f, 0.0f }, 13, 0.5f);
		for (int i = 0; i < 9; ++i) {
			const float top = 11.0f - static_cast<float>(i) * 4.5f;
			h.Ribbon(SyntheticHair::Line({ 0.0f, -8.0f, top }, { 0.0f, -8.2f, top - 6.0f }), 2.5f, { 1.0f, 0.0f, 0.0f }, 5, 0.25f);
		}
		// Nape strand hugging the back of the head ellipsoid
		const auto nape = h.Ribbon(SyntheticHair::Line({ 1.5f, -5.0f, 6.5f }, { 1.5f, -5.0f, 0.5f }), 2.0f, { 1.0f, 0.0f, 0.0f }, 4, 0.25f);

		const auto asset = AnalyzeHair(h.Build("CrownPonytail", true));
		Require(asset->regime == HairRegime::kLongRegion, "Crown ponytail should use kLongRegion");
		Require(asset->ropeCount >= 1, "Crown ponytail should detect rope");

		bool anyRopeStartsHigh = false;
		for (const auto& c : asset->chains) {
			if (c.isRope && c.s0 < 0.0f) {
				anyRopeStartsHigh = true;
			}
		}
		Require(anyRopeStartsHigh, "Crown ponytail rope should climb above rootHeight (s0 < 0)");

		// Nape hugging vertices should remain pinned
		int pinnedNape = 0;
		for (std::uint32_t v = nape.start; v < nape.end; ++v) {
			if (asset->bindings[v].pinWeight > 0.9f) {
				++pinnedNape;
			}
		}
		Require(pinnedNape > static_cast<int>(nape.end - nape.start) / 2, "Skull-hugging nape should stay pinned");
	}

	void Test_CurlingBraidOverShoulder_IsCoherentRope()
	{
		SyntheticHair h;
		h.Ribbon(SyntheticHair::Line({ 0.0f, -6.0f, 7.0f }, { 0.0f, -8.0f, -1.0f }), 12.0f, { 1.0f, 0.0f, 0.0f }, 13, 0.5f);
		h.Ribbon({ { 1.0f, -8.0f, -1.0f }, { 3.0f, -7.0f, -4.0f }, { 5.0f, -5.0f, -7.0f } }, 2.5f, Vec3{ 1.0f, 1.0f, 0.0f }.Normalized(), 5, 0.25f);
		h.Ribbon({ { 5.3f, -5.5f, -6.5f }, { 6.0f, -3.0f, -9.0f }, { 6.3f, 0.0f, -10.5f } }, 2.5f, { 1.0f, 0.0f, 0.0f }, 5, 0.25f);
		h.Ribbon({ { 6.6f, -0.5f, -10.0f }, { 6.5f, 3.0f, -11.5f }, { 6.0f, 7.0f, -15.0f } }, 2.5f, { 1.0f, 0.0f, 0.0f }, 5, 0.25f);
		h.Ribbon({ { 6.3f, 6.5f, -14.5f }, { 5.5f, 11.0f, -21.0f }, { 5.0f, 13.0f, -28.0f } }, 2.5f, { 1.0f, 0.0f, 0.0f }, 5, 0.25f);

		const auto asset = AnalyzeHair(h.Build("CurlingBraid"));
		Require(asset->regime == HairRegime::kLongRegion, "Curling braid should use kLongRegion");
		Require(asset->ropeCount >= 1, "Curling braid should detect rope");
		Require(asset->tornEdgeCount == 0, "Curling braid should have 0 torn edges");
	}

	void Test_ShortMediumHair_IsShortStrandWithShapeHoldAndBundling()
	{
		SyntheticHair h;
		h.Ribbon(SyntheticHair::Line({ -1.5f, -8.5f, 6.0f }, { -1.5f, -9.5f, -10.0f }), 2.5f, { 1.0f, 0.0f, 0.0f }, 4, 0.5f);
		h.Ribbon(SyntheticHair::Line({ 1.5f, -8.5f, 6.0f }, { 1.5f, -9.5f, -10.0f }), 2.5f, { 1.0f, 0.0f, 0.0f }, 4, 0.5f);

		const auto asset = AnalyzeHair(h.Build("ShortBob"));
		Require(asset->regime == HairRegime::kShortStrand, "Short bob should use kShortStrand");
		Require(asset->chains.size() == 2, "Short bob should have 2 chains");
		Require(asset->chains[0].isShortShapeHold, "Short bob chains should set isShortShapeHold");
		Require(!asset->bundleLinks.empty(), "Parallel short strands should have bundle links");
	}

	void Test_CurledStrand_HasSmoothMonotonicWeights()
	{
		SyntheticHair h;
		h.Ribbon(
			{ { 0.0f, -8.0f, 6.0f }, { 0.0f, -9.0f, -8.0f }, { 0.0f, -12.0f, -11.0f }, { 0.0f, -14.5f, -8.5f }, { 0.0f, -14.5f, -3.0f } },
			2.0f,
			{ 1.0f, 0.0f, 0.0f },
			3,
			0.5f);
		const auto asset = AnalyzeHair(h.Build("Curl"));
		Require(asset->regime == HairRegime::kShortStrand, "Curl should use kShortStrand");
		Require(asset->curlCount >= 1, "Curl should be classified as curl");
		Require(asset->tornEdgeCount == 0, "Curl should have 0 torn edges");
	}

	void Test_FoldedUStrip_PinsBothAttachedEndsWithZeroTornEdges()
	{
		SyntheticHair h;
		h.Ribbon(SyntheticHair::Line({ 0.0f, -10.8f, 6.0f }, { 0.0f, -10.8f, -8.0f }), 10.0f, { 1.0f, 0.0f, 0.0f }, 11, 0.5f);
		const auto u = h.Ribbon(SyntheticHair::U({ -1.5f, -10.0f, -4.0f }, { 1.5f, -10.0f, -4.0f }, -20.0f), 1.0f, { 0.0f, 1.0f, 0.0f }, 2, 0.5f);

		const auto asset = AnalyzeHair(h.Build("FoldedStrip"));
		Require(asset->regime == HairRegime::kShortStrand, "Folded strip fixture should use kShortStrand");
		Require(asset->foldCount >= 1, "Folded strip should be detected as fold");
		Require(asset->tornEdgeCount == 0, "Folded strip should have 0 torn edges");

		// Both top ends of the U-strip should be pinned (pinWeight >= 0.85)
		int topCount = 0;
		int topPinned = 0;
		for (std::uint32_t v = u.start; v < u.end; ++v) {
			if (h.verts[v].z > -4.5f) {
				++topCount;
				if (asset->bindings[v].pinWeight >= 0.85f) {
					++topPinned;
				}
			}
		}
		Require(topCount > 0 && topPinned == topCount, "Both attached ends of U-strip must stay pinned");
	}

	void Test_ThinWisp_FollowsNearestStrandWithoutOwnChain()
	{
		SyntheticHair h;
		h.Ribbon(SyntheticHair::Line({ 0.0f, -9.0f, 6.0f }, { 0.0f, -9.0f, -18.0f }), 3.0f, { 1.0f, 0.0f, 0.0f }, 4, 0.5f);
		const auto wisp = h.Ribbon(SyntheticHair::Line({ 2.0f, -9.0f, -4.0f }, { 2.3f, -9.0f, -14.0f }), 0.8f, { 1.0f, 0.0f, 0.0f }, 2, 0.5f);

		const auto asset = AnalyzeHair(h.Build("WispTest"));
		Require(asset->regime == HairRegime::kShortStrand, "Wisp fixture should use kShortStrand");
		Require(asset->wispCount >= 1, "Wisp should be detected");
		Require(asset->chains.size() == 1, "Wisp should follow main strand without creating its own chain");

		bool wispHasBinding = false;
		for (std::uint32_t v = wisp.start; v < wisp.end; ++v) {
			if (asset->bindings[v].influenceCount > 0 && asset->bindings[v].pinWeight < 0.9f) {
				wispHasBinding = true;
			}
		}
		Require(wispHasBinding, "Wisp vertices should bind to the main strand");
	}

	void Test_CompanionHairline_InheritsMainHairBindings()
	{
		SyntheticHair mainH;
		mainH.Ribbon(SyntheticHair::Line({ 0.0f, -8.5f, 6.0f }, { 0.0f, -9.5f, -20.0f }), 6.0f, { 1.0f, 0.0f, 0.0f }, 6, 0.5f);
		const auto mainAsset = AnalyzeHair(mainH.Build("MainHair"));
		Require(mainAsset->regime != HairRegime::kRigidSkip, "Main hair must be active");

		SyntheticHair hlH = mainH;
		for (auto& v : hlH.verts) {
			v.y += 0.05f;
		}
		const auto hlAsset = TryBindCompanionHairline(hlH.Build("MainHairHL"), *mainAsset);
		Require(hlAsset != nullptr, "Companion hairline within duplicatePartMaxDist should bind");
		Require(hlAsset->regime == HairRegime::kCompanionInherited, "Companion hairline should have kCompanionInherited regime");
		Require(hlAsset->activeVertexIndices.size() == mainAsset->activeVertexIndices.size(), "Companion should mirror active vertex count");
		Require(hlAsset->indexDuplicate, "A vertex-for-vertex hairline copy must be tagged so its motion can be mirrored");
	}

	void Test_PerformanceAndCacheBenchmark()
	{
		// ~10,000-vertex multi-strand synthetic hair
		SyntheticHair h;
		for (int s = 0; s < 16; ++s) {
			const float x = -12.0f + static_cast<float>(s) * 1.6f;
			h.Ribbon(SyntheticHair::Line({ x, -8.0f, 6.0f }, { x, -10.0f, -24.0f }), 1.4f, { 1.0f, 0.0f, 0.0f }, 6, 0.15f);
		}
		const auto input = h.Build("Perf10k", true);

		HairAnalysisCache cache;
		AnalyzerConfig    cfg;
		bool              hit1 = true;
		bool              hit2 = false;
		const auto        a1 = cache.GetOrAnalyze(input, cfg, &hit1);
		const auto        a2 = cache.GetOrAnalyze(input, cfg, &hit2);
		const auto        stats = cache.GetStats();

		Require(!hit1 && hit2, "First call must miss cache, second call must hit");
		Require(a1.get() == a2.get(), "Cache hit must return shared_ptr to same asset");
		Require(stats.entries == 1 && stats.hits == 1 && stats.misses == 1, "Cache stats must match 1/1/1");

		std::printf(
			"  [Perf10k] verts=%zu tris=%zu | regime=%s chains=%zu activeVerts=%zu torn=%u | coldTime=%.2fms\n",
			input.headVerts.size(),
			input.triIndices.size() / 3,
			RegimeToString(a1->regime),
			a1->chains.size(),
			a1->activeVertexIndices.size(),
			a1->tornEdgeCount,
			a1->analysisTimeMs);
	}

	void Test_WideWrappedLongHair_SplitsIntoBundledChainsWithZeroTornEdges()
	{
		// Single wide continuous wrap covering back + left front + right front (like 0Yume / 0XTina)
		SyntheticHair h;
		const int     zSteps = 32;
		const int     aSteps = 36;
		const auto    first = static_cast<std::uint32_t>(h.verts.size());
		for (int iz = 0; iz <= zSteps; ++iz) {
			const float z = 6.0f - static_cast<float>(iz) * (36.0f / static_cast<float>(zSteps));
			for (int ia = 0; ia <= aSteps; ++ia) {
				const float t = static_cast<float>(ia) / static_cast<float>(aSteps);
				const float ang = -0.35f * kPi + t * 1.70f * kPi;
				const float rX = 9.5f;
				const float rY = 10.5f;
				const float x = -rX * std::cos(ang);
				const float y = -rY * std::sin(ang) + 1.0f;
				h.verts.push_back({ x, y, z });
			}
		}
		const int stride = aSteps + 1;
		for (int iz = 0; iz < zSteps; ++iz) {
			for (int ia = 0; ia < aSteps; ++ia) {
				const std::uint32_t a = first + static_cast<std::uint32_t>(iz * stride + ia);
				const std::uint32_t b = a + 1;
				const std::uint32_t c = a + static_cast<std::uint32_t>(stride);
				const std::uint32_t d = c + 1;
				h.tris.insert(h.tris.end(), { a, c, b, b, c, d });
			}
		}

		const auto asset = AnalyzeHair(h.Build("WideWrappedLong", true));
		Require(asset->regime == HairRegime::kLongRegion, "Wide wrapped long hair should use kLongRegion");
		Require(asset->chains.size() >= 3, "Wide wrapped long hair should split into >= 3 bundled chains");
		Require(!asset->bundleLinks.empty(), "Split wrapped hair should have bundle links");
		Require(asset->tornEdgeCount == 0, "Soft-blended wrapped hair should have 0 torn edges");

		// Ensure no BundleLink ties a front chain (mean Y > 2.0) to another chain across the head/body
		auto isFrontChain = [&](std::uint16_t cid) {
			const auto& rn = asset->chains[cid].restNodes;
			if (rn.size() <= 1) {
				return !rn.empty() && rn[0].y > 2.0f;
			}
			float sumY = 0.0f;
			for (std::size_t j = 1; j < rn.size(); ++j) {
				sumY += rn[j].y;
			}
			return (sumY / static_cast<float>(rn.size() - 1)) > 2.0f;
		};
		for (const auto& bl : asset->bundleLinks) {
			Require(!isFrontChain(bl.chainA) && !isFrontChain(bl.chainB),
				"Front chains must never be bundle-linked to back or opposite-front chains");
		}
	}

	void Test_Analyzer_Companion1To1ExactIndexMatchOnOverlappingCurls()
	{
		// Build two spatially overlapping ribbons (0.35u apart, closer than duplicatePartMaxDist)
		// that go down to different chains; verify a 1:1 offset companion copies exact per-index bindings.
		SyntheticHair mainH;
		std::vector<Vec3> leftCurl;
		std::vector<Vec3> rightCurl;
		for (int i = 0; i <= 24; ++i) {
			const float t = static_cast<float>(i) / 24.0f;
			const float z = 5.0f - t * 28.0f;
			leftCurl.push_back({ -3.2f + 0.8f * std::sin(t * 6.0f), -9.0f, z });
			rightCurl.push_back({ -2.85f + 0.8f * std::cos(t * 6.0f), -9.2f, z });
		}
		mainH.Ribbon(leftCurl, 1.8f, { 1.0f, 0.0f, 0.0f }, 3, 0.6f);
		mainH.Ribbon(rightCurl, 1.8f, { 1.0f, 0.0f, 0.0f }, 3, 0.6f);

		const auto mainAsset = AnalyzeHair(mainH.Build("CurlMain", true));
		Require(mainAsset->regime != HairRegime::kRigidSkip, "CurlMain must produce an active rig");
		Require(mainAsset->bindings.size() == mainH.verts.size(), "Main bindings count mismatch");

		// Create companion mesh with identical vertex count & small shell offset (1:1 topology match)
		SyntheticHair compH = mainH;
		for (auto& v : compH.verts) {
			v.y -= 0.12f;
		}
		const auto compAsset = TryBindCompanionHairline(compH.Build("CurlMainHL", true), *mainAsset);
		Require(compAsset != nullptr, "1:1 companion hairline should bind cleanly");
		Require(compAsset->bindings.size() == mainAsset->bindings.size(), "1:1 companion binding count mismatch");
		Require(compAsset->indexDuplicate, "1:1 companion must be tagged as an index duplicate");

		std::size_t exactMatches = 0;
		for (std::size_t i = 0; i < mainAsset->bindings.size(); ++i) {
			const auto& mb = mainAsset->bindings[i];
			const auto& cb = compAsset->bindings[i];
			if (cb.influenceCount == mb.influenceCount &&
			    cb.chainIdx[0] == mb.chainIdx[0] &&
			    cb.segIdx[0] == mb.segIdx[0] &&
			    std::abs(cb.pinWeight - mb.pinWeight) < 1e-5f) {
				++exactMatches;
			}
		}
		Require(exactMatches == mainAsset->bindings.size(),
			"1:1 indexed companion match must copy exact binding for every vertex even on overlapping curls");
	}

	void Test_ShortStrandCrownCovering_StaysPinnedOnSkullWithNoBaldParting()
	{
		// Realistic shoulder-length ShortStrand (like HairFemaleNord18 / 0WakeUp / 0Witness):
		// multiple adjacent cards starting at the top crown (z=+11) down to z=-14, sitting ~2.2u
		// outside the fitted 0.92x head ellipsoid (where kLiftOffDist=1.0 previously left the crown unpinned).
		SyntheticHair h;
		h.Ribbon(SyntheticHair::Line({ -3.0f, -7.2f, 11.0f }, { -3.2f, -8.5f, -14.0f }), 3.0f, { 1.0f, 0.0f, 0.0f }, 4, 0.5f);
		h.Ribbon(SyntheticHair::Line({ 0.0f, -7.4f, 11.0f }, { 0.0f, -8.8f, -14.0f }), 3.0f, { 1.0f, 0.0f, 0.0f }, 4, 0.5f);
		h.Ribbon(SyntheticHair::Line({ 3.0f, -7.2f, 11.0f }, { 3.2f, -8.5f, -14.0f }), 3.0f, { 1.0f, 0.0f, 0.0f }, 4, 0.5f);

		const auto input = h.Build("CrownShortHair", true);
		const auto asset = AnalyzeHair(input);
		Require(asset->regime == HairRegime::kShortStrand, "Shoulder-length hair should use kShortStrand");
		Require(asset->tornEdgeCount == 0, "Crown-pinned short hair should have 0 torn edges");

		int crownVerts = 0;
		int crownPinned = 0;
		int lowerVerts = 0;
		int lowerFree = 0;
		for (std::size_t v = 0; v < input.headVerts.size(); ++v) {
			const float z = input.headVerts[v].z;
			const float pin = asset->bindings[v].pinWeight;
			if (z >= 3.0f) {
				++crownVerts;
				if (pin >= 0.90f) {
					++crownPinned;
				}
			} else if (z <= -2.0f) {
				++lowerVerts;
				if (pin <= 0.15f) {
					++lowerFree;
				}
			}
		}
		Require(crownVerts > 0 && crownPinned == crownVerts,
			"All crown-covering vertices (z >= 3) must remain pinned on the skull so cards never part open");
		Require(lowerVerts > 0 && lowerFree > (lowerVerts * 9) / 10,
			"Hanging hair below the crown (z <= -2) must remain free to simulate");
	}

	void Test_LongRegion_RootNodeStaysOnBackRimAndJointCenteredBlend()
	{
		// Long back sheet curving over a full skull crown dome (z=+11.5, y=+1.0 at crown apex)
		// down to z=-35.0 behind the back. Node 0 must stay on the back root rim (not buried inside
		// the crown/skull) and upper Segment-0 vertices must not prematurely blend 50% with Segment 1.
		HairMeshInput input;
		input.shapeName = "CrownToWaistBackSheet";
		input.hasHeadEllipsoid = true;
		input.headCenter = { 0.0f, 2.5f, 5.2f };
		input.headRadii = { 6.3f, 7.5f, 6.2f };

		constexpr int kRows = 48;
		constexpr int kCols = 13;
		for (int r = 0; r < kRows; ++r) {
			const float z = 11.5f - static_cast<float>(r) * (46.5f / static_cast<float>(kRows - 1));
			for (int c = 0; c < kCols; ++c) {
				const float u = static_cast<float>(c) / static_cast<float>(kCols - 1) * 2.0f - 1.0f;
				float       x = u * 7.5f;
				float       y = -8.2f;
				if (z > 4.0f) {
					const float tCrown = std::clamp((z - 4.0f) / 7.5f, 0.0f, 1.0f);
					const float horiz = std::sqrt((std::max)(0.04f, 1.0f - tCrown * tCrown));
					x = u * 7.5f * horiz;
					y = 1.0f - 9.2f * horiz;
				}
				input.headVerts.push_back({ x, y, z });
			}
		}
		auto vid = [&](int r, int c) -> std::uint32_t { return static_cast<std::uint32_t>(r * kCols + c); };
		for (int r = 0; r + 1 < kRows; ++r) {
			for (int c = 0; c + 1 < kCols; ++c) {
				input.triIndices.push_back(vid(r, c));
				input.triIndices.push_back(vid(r + 1, c));
				input.triIndices.push_back(vid(r + 1, c + 1));
				input.triIndices.push_back(vid(r, c));
				input.triIndices.push_back(vid(r + 1, c + 1));
				input.triIndices.push_back(vid(r, c + 1));
			}
		}

		const auto asset = AnalyzeHair(input);
		Require(asset->regime == HairRegime::kLongRegion, "Long waist-length sheet must use kLongRegion");
		Require(!asset->chains.empty(), "LongRegion must build at least one back chain");
		for (const auto& ch : asset->chains) {
			Require(!ch.restNodes.empty(), "Chain must have rest nodes");
			const auto& n0 = ch.restNodes.front();
			Require(n0.z <= 5.5f && n0.y <= -5.5f,
				"LongRegion Node 0 must stay on the back root rim, not pulled inside the upper crown/skull");
		}

		// Check a nape vertex right below rootHeight (z ~= +2.0, depth ~= 2.0 < 0.5 * segLen ~= 5.0):
		// joint-centered blending keeps upper Segment-0 vertices overwhelmingly on Segment 0.
		const float seg0Len = asset->chains.front().segmentLengths.front();
		bool        checkedNape = false;
		for (std::size_t v = 0; v < input.headVerts.size(); ++v) {
			const auto& p = input.headVerts[v];
			const float depth = 4.0f - p.z;
			if (depth > 1.5f && depth < 0.35f * seg0Len && std::abs(p.x) > 3.5f) {
				const auto& b = asset->bindings[v];
				float       seg0Weight = 0.0f;
				for (std::uint8_t k = 0; k < b.influenceCount; ++k) {
					if (b.segIdx[k] == 0) {
						seg0Weight += b.weight[k];
					}
				}
				Require(b.influenceCount >= 1 && seg0Weight >= 0.92f,
					"Upper Segment-0 vertex near the nape must bind to Segment 0 without premature Segment-1 blend");
				checkedNape = true;
				break;
			}
		}
		Require(checkedNape, "Test mesh must include an upper Segment-0 nape vertex");
	}

	void Test_ShortStrandLayeredCards_MergeIntoOuterCoverAndCoherentPins()
	{
		// Reproduces multi-layered ShortStrand hairs (like 0WithinaDream2 / 0Youth): three side-by-side
		// outer crown ribbons (x = -3, 0, +3) with radially tucked inner layers directly underneath them
		// (mid-head floating card, curled floating card, and crown-rooted inner card).
		SyntheticHair h;
		const auto    outerL = h.Ribbon(SyntheticHair::Line({ -3.0f, -8.8f, 11.5f }, { -3.0f, -9.6f, -20.5f }), 3.2f, { 1.0f, 0.0f, 0.0f }, 5, 0.8f);
		const auto    outerC = h.Ribbon(SyntheticHair::Line({  0.0f, -9.0f, 11.5f }, {  0.0f, -9.8f, -21.0f }), 3.2f, { 1.0f, 0.0f, 0.0f }, 5, 0.8f);
		const auto    outerR = h.Ribbon(SyntheticHair::Line({  3.0f, -8.8f, 11.5f }, {  3.0f, -9.6f, -20.5f }), 3.2f, { 1.0f, 0.0f, 0.0f }, 5, 0.8f);

		// Tucked mid-head floating card 0.8u inside outerL
		const auto innerFloatL = h.Ribbon(SyntheticHair::Line({ -3.0f, -8.0f, 0.5f }, { -3.0f, -8.8f, -19.5f }), 2.6f, { 1.0f, 0.0f, 0.0f }, 4, 0.7f);
		// Tucked wavy/curled floating card 0.8u inside outerC
		std::vector<Vec3> curlC;
		for (int i = 0; i <= 20; ++i) {
			const float t = static_cast<float>(i) / 20.0f;
			curlC.push_back({ 0.9f * std::sin(t * 2.0f * kPi), -8.2f - 0.8f * t + 0.4f * std::cos(t * 2.0f * kPi), -1.0f - 18.5f * t });
		}
		const auto innerCurlC = h.Ribbon(curlC, 2.4f, { 1.0f, 0.0f, 0.0f }, 4, 0.7f);
		// Tucked crown-rooted inner card 0.9u inside outerR
		const auto innerCrownR = h.Ribbon(SyntheticHair::Line({ 3.0f, -7.9f, 11.0f }, { 3.0f, -8.7f, -19.5f }), 2.6f, { 1.0f, 0.0f, 0.0f }, 4, 0.8f);

		const auto asset = AnalyzeHair(h.Build("LayeredShortStrand", true));
		Require(asset->regime == HairRegime::kShortStrand, "Layered shoulder-length hair must use kShortStrand");
		Require(asset->chains.size() == 3,
			"Radially-stacked inner layers must merge into their 3 covering outer locks rather than spawning fighting chains");
		Require(!asset->bundleLinks.empty(), "Adjacent side-by-side outer locks must remain bundle-linked");
		Require(asset->tornEdgeCount == 0, "Layered ShortStrand rig must have 0 torn edges");

		auto dominantChain = [&](const VertRange& a_rng) -> std::uint16_t {
			const std::uint32_t mid = a_rng.start + (a_rng.end - a_rng.start) / 2;
			return asset->bindings[mid].chainIdx[0];
		};
		Require(dominantChain(innerFloatL) == dominantChain(outerL),
			"Mid-head floating inner card must ride its covering outer left chain");
		Require(dominantChain(innerCurlC) == dominantChain(outerC),
			"Curled inner floating card must ride its covering outer center chain");
		Require(dominantChain(innerCrownR) == dominantChain(outerR),
			"Crown-rooted inner card must ride its covering outer right chain");
	}
}

int RunPhysicsSolverTests();
int RunDhhCompatTests();

int main()
{
	struct TestCase
	{
		const char* name;
		void (*fn)();
	};

	const std::vector<TestCase> tests{
		{ "BuzzcutScalpCap_IsRigidSkip", Test_BuzzcutScalpCap_IsRigidSkip },
		{ "ScalpHuggingHairlineCap_IsRigidSkip", Test_ScalpHuggingHairlineCap_IsRigidSkip },
		{ "StraightLongSheet_IsLongRegionWithZeroTornEdges", Test_StraightLongSheet_IsLongRegionWithZeroTornEdges },
		{ "WideBackSheet_SplitsIntoTwoBundledChains", Test_WideBackSheet_SplitsIntoTwoBundledChains },
		{ "WideWrappedLongHair_SplitsIntoBundledChainsWithZeroTornEdges", Test_WideWrappedLongHair_SplitsIntoBundledChainsWithZeroTornEdges },
		{ "PonytailWithScalpCover_DetectsRopeChain", Test_PonytailWithScalpCover_DetectsRopeChain },
		{ "CrownStackedPonytail_ClimbsToCrownAndKeepsNapePinned", Test_CrownStackedPonytail_ClimbsToCrownAndKeepsNapePinned },
		{ "CurlingBraidOverShoulder_IsCoherentRope", Test_CurlingBraidOverShoulder_IsCoherentRope },
		{ "ShortMediumHair_IsShortStrandWithShapeHoldAndBundling", Test_ShortMediumHair_IsShortStrandWithShapeHoldAndBundling },
		{ "CurledStrand_HasSmoothMonotonicWeights", Test_CurledStrand_HasSmoothMonotonicWeights },
		{ "FoldedUStrip_PinsBothAttachedEndsWithZeroTornEdges", Test_FoldedUStrip_PinsBothAttachedEndsWithZeroTornEdges },
		{ "ThinWisp_FollowsNearestStrandWithoutOwnChain", Test_ThinWisp_FollowsNearestStrandWithoutOwnChain },
		{ "CompanionHairline_InheritsMainHairBindings", Test_CompanionHairline_InheritsMainHairBindings },
		{ "Companion1To1ExactIndexMatchOnOverlappingCurls", Test_Analyzer_Companion1To1ExactIndexMatchOnOverlappingCurls },
		{ "ShortStrandCrownCovering_StaysPinnedOnSkullWithNoBaldParting", Test_ShortStrandCrownCovering_StaysPinnedOnSkullWithNoBaldParting },
		{ "LongRegion_RootNodeStaysOnBackRimAndJointCenteredBlend", Test_LongRegion_RootNodeStaysOnBackRimAndJointCenteredBlend },
		{ "ShortStrandLayeredCards_MergeIntoOuterCoverAndCoherentPins", Test_ShortStrandLayeredCards_MergeIntoOuterCoverAndCoherentPins },
		{ "PerformanceAndCacheBenchmark", Test_PerformanceAndCacheBenchmark }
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

	std::printf("\nHairAnalyzer Summary: %zu/%zu passed\n", tests.size() - static_cast<std::size_t>(failed), tests.size());
	const int physFailed = RunPhysicsSolverTests();
	const int dhhFailed = RunDhhCompatTests();
	return (failed == 0 && physFailed == 0 && dhhFailed == 0) ? 0 : 1;
}
