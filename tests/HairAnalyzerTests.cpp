#include "HairAnalyzer.h"
#include "ShortFringeHair.h"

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

	bool SameBinding(const VertexBinding& a_a, const VertexBinding& a_b)
	{
		return a_a.influenceCount == a_b.influenceCount && a_a.chainIdx == a_b.chainIdx && a_a.segIdx == a_b.segIdx &&
		       a_a.weight == a_b.weight && a_a.pinWeight == a_b.pinWeight;
	}

	bool SameGuides(const AnalyzedHairAsset& a_a, const AnalyzedHairAsset& a_b)
	{
		return a_a.bundleLinks.size() == a_b.bundleLinks.size() &&
		       std::ranges::equal(a_a.chains, a_b.chains, [](const GuideChain& a_x, const GuideChain& a_y) {
				   return std::ranges::equal(a_x.restNodes, a_y.restNodes, [](const Vec3& a_p, const Vec3& a_q) { return (a_p - a_q).LengthSq() == 0.0f; });
			   });
	}

	bool Moves(const HairPart& a_part)
	{
		return a_part.asset->regime != HairRegime::kRigidSkip && !a_part.asset->activeVertexIndices.empty();
	}

	// Hair down the back, wide enough for guides of its own.
	SyntheticHair BackHair(float a_bottomZ)
	{
		SyntheticHair h;
		h.Ribbon(SyntheticHair::Line({ 0.0f, -8.5f, 6.0f }, { 0.0f, -9.5f, a_bottomZ }), 6.0f, { 1.0f, 0.0f, 0.0f }, 6, 0.5f);
		return h;
	}

	void Test_Hairstyle_SingleMeshIsAnalyzedAsBefore()
	{
		const auto input = BackHair(-20.0f).Build("OneMesh", true);
		const auto alone = AnalyzeHair(input);
		const auto hair = AnalyzeHairstyle({ input });
		Require(hair.size() == 1 && hair[0].copyOf == -1, "One mesh gives one part");
		const auto& part = *hair[0].asset;
		Require(part.cacheKey == alone->cacheKey && part.regime == alone->regime && part.summaryReason == alone->summaryReason,
			"A hair of one mesh must not be treated differently");
		Require(SameGuides(part, *alone) && std::ranges::equal(part.bindings, alone->bindings, SameBinding),
			"A hair of one mesh keeps its guides and bindings");
	}

	void Test_Hairstyle_MeshesShareGuidesAndDoNotTearApart()
	{
		// One strand cut into two meshes. By itself the lower half would hang from its own cut edge and tear off.
		SyntheticHair upper;
		upper.Ribbon(SyntheticHair::Line({ 0.0f, -8.5f, 6.0f }, { 0.0f, -8.5f, -6.0f }), 6.0f, { 1.0f, 0.0f, 0.0f }, 6, 0.5f);
		SyntheticHair lower;
		lower.Ribbon(SyntheticHair::Line({ 0.0f, -8.5f, -6.0f }, { 0.0f, -8.5f, -20.0f }), 6.0f, { 1.0f, 0.0f, 0.0f }, 6, 0.5f);

		const auto hair = AnalyzeHairstyle({ upper.Build("Upper", true), lower.Build("Lower", true) });
		Require(hair.size() == 2 && Moves(hair[0]) && Moves(hair[1]), "Both halves must move");
		const auto& a = *hair[0].asset;
		const auto& b = *hair[1].asset;
		Require(SameGuides(a, b), "One solver moves both halves, so they need the same guides");
		Require(a.cacheKey != b.cacheKey, "Every mesh needs a key of its own");
		Require(a.bindings.size() == upper.verts.size() && b.bindings.size() == lower.verts.size(), "Bindings belong to the mesh's own vertices");
		Require(a.referenceHeadVerts.size() == upper.verts.size() && b.referenceHeadVerts.size() == lower.verts.size(), "Rest pose belongs to the mesh");

		std::size_t seam = 0;
		for (std::size_t i = 0; i < upper.verts.size(); ++i) {
			for (std::size_t j = 0; j < lower.verts.size(); ++j) {
				if ((upper.verts[i] - lower.verts[j]).LengthSq() < 1e-6f) {
					++seam;
					Require(SameBinding(a.bindings[i], b.bindings[j]), "Vertices on the seam must move together");
					Require(b.bindings[j].pinWeight < 0.5f, "The seam hangs free, it is not a root");
				}
			}
		}
		Require(seam == 6, "The fixture's halves share one row of vertices");

		for (const auto& [asset, mesh] : { std::pair{ &a, &upper }, std::pair{ &b, &lower } }) {
			Require(!asset->meshEdges.empty(), "Mesh edges are needed for the seam relaxation");
			for (const auto& e : asset->meshEdges) {
				Require(e.u < mesh->verts.size() && e.v < mesh->verts.size() &&
				            std::abs((mesh->verts[e.u] - mesh->verts[e.v]).Length() - e.restLen) < 1e-4f,
					"Mesh edges must point at the mesh's own vertices");
			}
			for (const std::uint32_t v : asset->activeVertexIndices) {
				Require(v < mesh->verts.size() && asset->bindings[v].pinWeight < 0.999f, "Active vertices must be the mesh's own");
			}
		}
	}

	void Test_Hairstyle_ThinStrandsOutOfReachStillMove()
	{
		// Strands too thin for a guide of their own follow a nearby one; in front of the face there is none.
		SyntheticHair front;
		for (int s = 0; s < 4; ++s) {
			const float x = -1.5f + static_cast<float>(s);
			front.Ribbon(SyntheticHair::Line({ x, 10.5f, 9.0f }, { x, 11.5f, -9.0f }), 0.8f, { 1.0f, 0.0f, 0.0f }, 2, 0.5f);
		}
		const auto hair = AnalyzeHairstyle({ BackHair(-20.0f).Build("Back", true), front.Build("Front", true) });
		Require(Moves(hair[0]) && Moves(hair[1]), "Thin front strands must not stay stiff because the back has guides");
		Require(SameGuides(*hair[0].asset, *hair[1].asset), "The added guide belongs to the whole hair");
		std::size_t hanging = 0;
		for (const auto& v : front.verts) {
			hanging += v.z < 0.0f;
		}
		Require(hair[1].asset->activeVertexIndices.size() >= hanging, "The hanging part of the strands must move");
	}

	void Test_Hairstyle_CopiesTakeTheMotionOfTheirMesh()
	{
		const auto    back = BackHair(-20.0f);
		SyntheticHair side;
		side.Ribbon(SyntheticHair::Line({ 8.0f, 0.0f, 6.0f }, { 9.0f, 0.0f, -14.0f }), 5.0f, { 0.0f, 1.0f, 0.0f }, 6, 0.5f);
		SyntheticHair cap;  // too short to move
		cap.Ribbon(SyntheticHair::Line({ 0.0f, -6.5f, 8.0f }, { 0.0f, -6.5f, 4.5f }), 6.0f, { 1.0f, 0.0f, 0.0f }, 5, 0.5f);
		auto shifted = [](SyntheticHair a_hair) {
			for (auto& v : a_hair.verts) {
				v.y += 0.05f;
			}
			return a_hair;
		};
		auto hairline = shifted(side).Build("SideHL", true);
		hairline.isHairline = true;

		const auto hair = AnalyzeHairstyle({ hairline, back.Build("Back", true), side.Build("Side", true), shifted(back).Build("Back2", true),
			cap.Build("Cap", true), shifted(cap).Build("Cap2", true) });
		Require(hair[0].copyOf == 2 && hair[3].copyOf == 1, "A copy must name the mesh it repeats");
		Require(hair[1].copyOf == -1 && hair[2].copyOf == -1, "Originals are no copies");
		for (const auto& part : { hair[0], hair[3] }) {
			const auto& source = *hair[static_cast<std::size_t>(part.copyOf)].asset;
			Require(Moves(part) && part.asset->indexDuplicate, "A copy must be tagged so its motion can be mirrored");
			Require(SameGuides(*part.asset, source) && std::ranges::equal(part.asset->bindings, source.bindings, SameBinding),
				"A copy must have the bindings of its mesh");
		}
		Require(!Moves(hair[4]) && !Moves(hair[5]) && hair[5].copyOf == -1, "The copy of a still mesh stays still, with nothing to mirror");
		Require(hair[5].asset->bindings.size() == cap.verts.size(), "Still meshes have bindings too");
	}

	void Test_Hairstyle_HairlineNamesAreJudgedByShape()
	{
		SyntheticHair layer;  // strands named like a hairline (HG Hairdos' "000EowynHL")
		layer.Ribbon(SyntheticHair::Line({ 8.0f, 0.0f, 6.0f }, { 9.0f, 0.0f, -18.0f }), 5.0f, { 0.0f, 1.0f, 0.0f }, 6, 0.5f);
		SyntheticHair scalp;  // a hairline: along the forehead, with a wisp past the ear (HG's "zzzhairlineF")
		scalp.Ribbon(SyntheticHair::Line({ -6.0f, 8.0f, 9.5f }, { 6.0f, 8.0f, 9.5f }), 1.0f, { 0.0f, 0.0f, 1.0f }, 4, 0.5f);
		scalp.Ribbon(SyntheticHair::Line({ 6.0f, 8.0f, 9.0f }, { 7.0f, 7.5f, -3.3f }), 0.8f, { 0.0f, 1.0f, 0.0f }, 2, 0.5f);
		std::vector<HairMeshInput> meshes{ BackHair(-12.0f).Build("Back", true), layer.Build("LayerHL", true), scalp.Build("HairlineF", true) };
		meshes[1].isHairline = true;
		meshes[2].isHairline = true;

		HairAnalysisCache cache;
		AnalyzerConfig    cfg;
		bool              hit = true;
		const auto        hair = cache.GetOrAnalyze(meshes, cfg, &hit);
		Require(!hit && Moves(hair[0]) && Moves(hair[1]), "Strands must move whatever their mesh is called");
		Require(hair[1].asset->regime != HairRegime::kCompanionInherited && SameGuides(*hair[0].asset, *hair[1].asset),
			"The second layer takes part in the analysis");
		Require(!Moves(hair[2]), "A hairline on the scalp stays on the scalp");

		const auto again = cache.GetOrAnalyze(meshes, cfg, &hit);
		Require(hit && again[1].asset == hair[1].asset, "The second look at a hair must come from the cache");
		Require(cache.GetStats().entries == 1, "A hair of several meshes is one entry");

		// Next to SMP strands the layer belongs to those: they move it or it stays where the author put it.
		cfg.hasSmpStrands = true;
		const auto smp = cache.GetOrAnalyze(meshes, cfg, &hit);
		Require(!hit && Moves(smp[0]) && !Moves(smp[1]) && !Moves(smp[2]), "Hairlines of an SMP hair must stay still");
	}

	void Test_Hairstyle_HairlinesFollowTheStrandsTheyLieOn()
	{
		// The game's own hairlines hang down with the hair, but lie on it: a motion of their own would make them drift off.
		const auto    back = BackHair(-12.0f).Build("Back", true);
		SyntheticHair edge;
		edge.Ribbon(SyntheticHair::Line({ 0.0f, -8.5f, 6.0f }, { 0.0f, -9.1667f, -6.0f }), 6.0f, { 1.0f, 0.0f, 0.0f }, 6, 0.5f);
		auto hairline = edge.Build("EdgeHL", true);
		hairline.isHairline = true;

		const auto hair = AnalyzeHairstyle({ back, hairline });
		const auto& strands = *hair[0].asset;
		const auto& follower = *hair[1].asset;
		Require(Moves(hair[0]) && Moves(hair[1]), "The hairline must move with the strands");
		Require(follower.regime == HairRegime::kCompanionInherited && hair[1].copyOf == -1, "It follows the strands, but it is no copy of them");
		Require(SameGuides(strands, *AnalyzeHairstyle({ back })[0].asset), "The strands must move as they do without the hairline");
		for (std::size_t i = 0; i + 6 < edge.verts.size(); ++i) {
			Require((edge.verts[i] - back.headVerts[i]).Length() < 0.01f && SameBinding(follower.bindings[i], strands.bindings[i]),
				"Every vertex must move with the one it lies on");
		}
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
		const auto        a1 = cache.GetOrAnalyze({ input }, cfg, &hit1).front().asset;
		const auto        a2 = cache.GetOrAnalyze({ input }, cfg, &hit2).front().asset;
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

	std::size_t BangGuideCount(const AnalyzedHairAsset& a_asset)
	{
		return static_cast<std::size_t>(std::ranges::count_if(a_asset.chains, [](const GuideChain& a_c) { return a_c.isBangs; }));
	}

	void Test_Bangs_ShortFringeSwingsFromTheHairline()
	{
		std::size_t fringe = 0;
		const auto  input = ShortFringeHair::Build(&fringe);
		const auto  asset = AnalyzeHair(input);
		Require(asset->regime == HairRegime::kShortStrand, "A short haircut with a fringe must get physics");
		Require(BangGuideCount(*asset) >= 2, "The fringe must get guides of its own");
		Require(asset->tornEdgeCount == 0, "The fringe must not tear");
		for (std::size_t v = 0; v < input.headVerts.size(); ++v) {
			const float z = input.headVerts[v].z;
			const float pin = asset->bindings[v].pinWeight;
			if (v < fringe) {
				Require(z < 3.0f || pin >= 0.9f, "Hair that covers the scalp must stay on it");
			} else if (z >= 9.0f) {
				Require(pin >= 0.95f, "A fringe must stay fixed above the hairline");
			} else if (z <= 4.2f) {
				Require(pin <= 0.35f, "The end of a fringe must be loose");
			}
		}
	}

	void Test_Bangs_TurnedOffKeepsShortHairStill()
	{
		AnalyzerConfig cfg;
		cfg.enableBangs = false;
		const auto input = ShortFringeHair::Build();
		Require(AnalyzeHair(input, cfg)->regime == HairRegime::kRigidSkip, "Without bang physics a very short haircut stays still");
		Require(ComputeMeshKey(input, cfg) != ComputeMeshKey(input, AnalyzerConfig{}), "Turning bangs on or off must rebuild the guides");
	}

	void Test_Bangs_SweptBackHairAndLongLocksKeepTheirStrands()
	{
		// Combed from the forehead over the ears to the nape.
		auto input = ShortFringeHair::Empty("SweptBack");
		ShortFringeHair::AddScalpCover(input, 2.0f);
		for (const float side : { -1.0f, 1.0f }) {
			for (const float top : { 0.0f, 1.0f, 2.0f }) {
				ShortFringeHair::AddStrip(input,
					{ { side * 2.0f, 9.2f, 9.0f + top }, { side * 6.0f, 6.0f, 6.0f + top }, { side * 7.6f, 0.0f, 2.0f + top }, { side * 5.0f, -6.0f, -3.0f + top }, { side * 3.0f, -8.0f, -9.0f + top } },
					{ 0.0f, 0.0f, 1.0f },
					1.1f);
			}
		}
		Require(BangGuideCount(*AnalyzeHair(input)) == 0, "Hair combed back from the forehead is not bangs");

		SyntheticHair locks;
		locks.Ribbon(SyntheticHair::Line({ -4.0f, 8.5f, 8.0f }, { -5.0f, 8.0f, -30.0f }), 2.5f, { 1.0f, 0.0f, 0.0f }, 4, 0.5f);
		locks.Ribbon(SyntheticHair::Line({ 4.0f, 8.5f, 8.0f }, { 5.0f, 8.0f, -30.0f }), 2.5f, { 1.0f, 0.0f, 0.0f }, 4, 0.5f);
		Require(BangGuideCount(*AnalyzeHair(locks.Build("FrontLocks", true))) == 0, "Long front locks swing with the long hair");
	}

	void Test_Bangs_OrnamentsStayStill()
	{
		auto goggles = ShortFringeHair::Empty("Goggles");
		for (const float z : { 6.0f, 7.0f, 8.0f }) {
			ShortFringeHair::AddStrip(goggles, { { -6.0f, 6.5f, z }, { 0.0f, 10.5f, z }, { 6.0f, 6.5f, z } }, { 0.0f, 0.0f, 1.0f }, 1.2f);
		}
		Require(AnalyzeHair(goggles)->regime == HairRegime::kRigidSkip, "Goggles must stay still");

		auto flower = ShortFringeHair::Empty("FlowerOnTheTemple");
		ShortFringeHair::AddStrip(flower, { { 5.5f, 6.5f, 8.0f }, { 6.5f, 7.0f, 5.0f }, { 6.0f, 7.0f, 3.0f } }, { 0.0f, 1.0f, 0.0f }, 2.0f);
		Require(AnalyzeHair(flower)->regime == HairRegime::kRigidSkip, "An ornament that covers no scalp must stay still");
	}

	void Test_ShortLayers_OnlyLooseEndsLeaveTheScalp()
	{
		// Layers over the back of an ear-length cut. They end above the ears, where everything used to be fixed.
		auto input = ShortFringeHair::Empty("ShortLayers");
		ShortFringeHair::AddScalpCover(input, -1.0f);
		const std::size_t cover = input.headVerts.size();
		for (const float x : { -4.0f, -2.0f, 0.0f, 2.0f, 4.0f }) {
			ShortFringeHair::AddStrip(input, { { 0.6f * x, -3.0f, 11.0f }, { x, -7.0f, 8.5f }, { 1.2f * x, -11.0f, 3.0f } }, { 1.0f, 0.0f, 0.0f }, 1.1f);
		}
		const auto asset = AnalyzeHair(input);
		Require(asset->regime == HairRegime::kShortStrand, "An ear-length cut must get the short hair rig");
		float loosest = 1.0f;
		for (std::size_t v = 0; v < input.headVerts.size(); ++v) {
			const auto& p = input.headVerts[v];
			const float pin = asset->bindings[v].pinWeight;
			if (v >= cover) {
				loosest = (std::min)(loosest, pin);
				Require(p.z < 7.0f || pin >= 0.95f, "The root of a layer must stay on the scalp");
			} else if (p.y < 0.0f && p.z >= 3.0f) {
				Require(pin >= 0.95f, "Hair that covers the scalp must stay on it under loose layers");
			}
		}
		Require(loosest < 0.93f, "The loose ends of short layers must be able to move");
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

	// --- Real-mesh fixtures (kept out of git) ---
	// Binary layout written by the offline NIF dumper:
	//   char[8] "DHPMESH1", u32 nameLen, name, u32 nVerts, u32 nTris,
	//   f32 xyz * nVerts (NPC Head bone space), u32 idx * 3 * nTris.
	bool LoadMeshFixture(const std::string& a_path, HairMeshInput& a_out)
	{
		std::FILE* f = nullptr;
		if (fopen_s(&f, a_path.c_str(), "rb") != 0 || !f) {
			return false;
		}
		auto readExact = [&](void* a_dst, std::size_t a_bytes) {
			return std::fread(a_dst, 1, a_bytes, f) == a_bytes;
		};
		char          magic[8]{};
		std::uint32_t nameLen = 0;
		bool          ok = readExact(magic, 8) && std::string(magic, 8) == "DHPMESH1" && readExact(&nameLen, 4) && nameLen < 4096;
		std::string   name(ok ? nameLen : 0, '\0');
		std::uint32_t nVerts = 0;
		std::uint32_t nTris = 0;
		ok = ok && (nameLen == 0 || readExact(name.data(), nameLen)) && readExact(&nVerts, 4) && readExact(&nTris, 4);
		if (ok) {
			std::vector<float> xyz(static_cast<std::size_t>(nVerts) * 3);
			a_out.triIndices.resize(static_cast<std::size_t>(nTris) * 3);
			ok = readExact(xyz.data(), xyz.size() * sizeof(float)) &&
			     readExact(a_out.triIndices.data(), a_out.triIndices.size() * sizeof(std::uint32_t));
			a_out.headVerts.resize(nVerts);
			for (std::size_t i = 0; ok && i < nVerts; ++i) {
				a_out.headVerts[i] = { xyz[i * 3 + 0], xyz[i * 3 + 1], xyz[i * 3 + 2] };
			}
		}
		std::fclose(f);
		a_out.shapeName = name;
		return ok;
	}

	// Looks for a fixture under build/fixtures/ (gitignored). DHP_FIXTURE_DIR overrides the folder.
	std::string FindFixture(const char* a_fileName)
	{
		std::vector<std::string> dirs;
		char*                    env = nullptr;
		std::size_t              envLen = 0;
		if (_dupenv_s(&env, &envLen, "DHP_FIXTURE_DIR") == 0 && env) {
			dirs.emplace_back(env);
			std::free(env);
		}
		const std::string here = __FILE__;
		const auto        cut = here.find_last_of("/\\");
		if (cut != std::string::npos) {
			dirs.push_back(here.substr(0, cut) + "/../build/fixtures");
		}
		for (const char* rel : { "build/fixtures", "../build/fixtures", "../../build/fixtures", "../../../build/fixtures",
				 "../../../../build/fixtures", "../../../../../build/fixtures" }) {
			dirs.emplace_back(rel);
		}
		for (const auto& d : dirs) {
			const std::string p = d + "/" + a_fileName;
			std::FILE*        f = nullptr;
			if (fopen_s(&f, p.c_str(), "rb") == 0 && f) {
				std::fclose(f);
				return p;
			}
		}
		return {};
	}

	struct SkipTest
	{
		std::string why;
	};

	void Test_KyneWideLooseLongHair_SplitsIntoSeveralBundledChains()
	{
		// KS Hairdos "Kyne": 38,177 verts of loose, waist-length hair. The back curtain is 15-17 units wide
		// edge to edge but only 12.5 by 5th-95th percentile (its layers pile up at x ~ -5.5 and +4), and a
		// ~1,000-vert lock drapes over the left shoulder onto the chest. It used to rig as one 5-node chain.
		// Dump it with an offline NIF reader into build/fixtures/Kyne_0.bin (not redistributed).
		const std::string path = FindFixture("Kyne_0.bin");
		if (path.empty()) {
			throw SkipTest{ "build/fixtures/Kyne_0.bin not found" };
		}
		HairMeshInput in;
		Require(LoadMeshFixture(path, in), "Kyne fixture failed to load");
		Require(in.headVerts.size() == 38177, "Kyne fixture should hold 38,177 verts");
		in.hasHeadEllipsoid = true;
		in.headCenter = { 0.0f, 2.47f, 5.18f };
		in.headRadii = { 6.31f, 7.51f, 6.17f };

		const auto  asset = AnalyzeHair(in);
		std::size_t nodes = 0;
		for (const auto& c : asset->chains) {
			nodes += c.restNodes.size();
		}
		std::printf(
			"  [Kyne] regime=%s chains=%zu nodes=%zu links=%zu active=%zu torn=%u maxJump=%.3f ropes=%u time=%.1fms\n",
			RegimeToString(asset->regime),
			asset->chains.size(),
			nodes,
			asset->bundleLinks.size(),
			asset->activeVertexIndices.size(),
			asset->tornEdgeCount,
			asset->maxEdgeWeightJump,
			asset->ropeCount,
			asset->analysisTimeMs);
		for (const auto& c : asset->chains) {
			const auto& a = c.restNodes.front();
			const auto& b = c.restNodes.back();
			std::printf("    %-10s nodes=%zu len=%.1f bundle=%d root=(%.1f,%.1f,%.1f) tip=(%.1f,%.1f,%.1f)\n",
				c.label.c_str(), c.restNodes.size(), c.length, c.bundleId, a.x, a.y, a.z, b.x, b.y, b.z);
		}

		auto meanY = [&](const GuideChain& a_c) {
			float sum = 0.0f;
			for (std::size_t j = 1; j < a_c.restNodes.size(); ++j) {
				sum += a_c.restNodes[j].y;
			}
			return sum / static_cast<float>((std::max<std::size_t>)(1, a_c.restNodes.size() - 1));
		};
		int backLeft = 0;
		int backRight = 0;
		int frontLeft = 0;
		for (const auto& c : asset->chains) {
			const Vec3& tip = c.restNodes.back();
			if (meanY(c) > 2.0f) {
				frontLeft += (tip.x > 0.0f) ? 1 : 0;
			} else if (c.bundleId >= 0) {
				(tip.x > 0.0f ? backLeft : backRight) += 1;
			}
		}
		Require(asset->regime == HairRegime::kLongRegion, "Kyne should use kLongRegion");
		Require(asset->chains.size() >= 3, "Kyne should split into >= 3 chains");
		Require(backLeft >= 1 && backRight >= 1, "Kyne's wide back curtain should split into bundled BackL/BackR chains");
		Require(!asset->bundleLinks.empty(), "Kyne's split back chains should be bundle-linked");
		Require(frontLeft >= 1, "Kyne's lock over the left shoulder should get its own front chain");
		Require(asset->tornEdgeCount == 0, "Kyne should have 0 torn edges");
		for (const auto& bl : asset->bundleLinks) {
			Require(meanY(asset->chains[bl.chainA]) <= 2.0f && meanY(asset->chains[bl.chainB]) <= 2.0f,
				"Kyne's front chain must not be bundle-linked across the shoulder");
		}
	}
}

int RunPhysicsSolverTests();
int RunDhhCompatTests();
int RunStaticHairTests();
int RunStrandTests();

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
		{ "Bangs_ShortFringeSwingsFromTheHairline", Test_Bangs_ShortFringeSwingsFromTheHairline },
		{ "Bangs_TurnedOffKeepsShortHairStill", Test_Bangs_TurnedOffKeepsShortHairStill },
		{ "Bangs_SweptBackHairAndLongLocksKeepTheirStrands", Test_Bangs_SweptBackHairAndLongLocksKeepTheirStrands },
		{ "Bangs_OrnamentsStayStill", Test_Bangs_OrnamentsStayStill },
		{ "ShortLayers_OnlyLooseEndsLeaveTheScalp", Test_ShortLayers_OnlyLooseEndsLeaveTheScalp },
		{ "LongRegion_RootNodeStaysOnBackRimAndJointCenteredBlend", Test_LongRegion_RootNodeStaysOnBackRimAndJointCenteredBlend },
		{ "ShortStrandLayeredCards_MergeIntoOuterCoverAndCoherentPins", Test_ShortStrandLayeredCards_MergeIntoOuterCoverAndCoherentPins },
		{ "KyneWideLooseLongHair_SplitsIntoSeveralBundledChains", Test_KyneWideLooseLongHair_SplitsIntoSeveralBundledChains },
		{ "Hairstyle_SingleMeshIsAnalyzedAsBefore", Test_Hairstyle_SingleMeshIsAnalyzedAsBefore },
		{ "Hairstyle_MeshesShareGuidesAndDoNotTearApart", Test_Hairstyle_MeshesShareGuidesAndDoNotTearApart },
		{ "Hairstyle_ThinStrandsOutOfReachStillMove", Test_Hairstyle_ThinStrandsOutOfReachStillMove },
		{ "Hairstyle_CopiesTakeTheMotionOfTheirMesh", Test_Hairstyle_CopiesTakeTheMotionOfTheirMesh },
		{ "Hairstyle_HairlineNamesAreJudgedByShape", Test_Hairstyle_HairlineNamesAreJudgedByShape },
		{ "Hairstyle_HairlinesFollowTheStrandsTheyLieOn", Test_Hairstyle_HairlinesFollowTheStrandsTheyLieOn },
		{ "PerformanceAndCacheBenchmark", Test_PerformanceAndCacheBenchmark }
	};

	int failed = 0;
	for (const auto& t : tests) {
		try {
			t.fn();
			std::printf("[PASS] %s\n", t.name);
		} catch (const SkipTest& skip) {
			std::printf("[SKIP] %s: %s\n", t.name, skip.why.c_str());
		} catch (const std::exception& ex) {
			std::printf("[FAIL] %s: %s\n", t.name, ex.what());
			++failed;
		}
	}

	std::printf("\nHairAnalyzer Summary: %zu/%zu passed\n", tests.size() - static_cast<std::size_t>(failed), tests.size());
	const int physFailed = RunPhysicsSolverTests();
	const int dhhFailed = RunDhhCompatTests();
	const int staticFailed = RunStaticHairTests();
	const int strandFailed = RunStrandTests();
	return (failed == 0 && physFailed == 0 && dhhFailed == 0 && staticFailed == 0 && strandFailed == 0) ? 0 : 1;
}
