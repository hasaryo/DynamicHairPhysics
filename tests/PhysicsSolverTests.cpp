#include "HairAnalyzer.h"
#include "PhysicsSolver.h"
#include "RestFrame.h"
#include "ShortFringeHair.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <type_traits>
#include <vector>

namespace
{
	using namespace DynamicHairPhysics::Math;
	using namespace DynamicHairPhysics::Analysis;
	using namespace DynamicHairPhysics::Physics;

	constexpr float kPi = 3.14159265358979323846f;

	void Require(bool a_cond, const char* a_msg)
	{
		if (!a_cond) {
			throw std::runtime_error(a_msg);
		}
	}

	Mat3 RotX(float a_rad) noexcept
	{
		const float c = std::cos(a_rad);
		const float s = std::sin(a_rad);
		return { {
			{ 1.0f, 0.0f, 0.0f },
			{ 0.0f, c, -s },
			{ 0.0f, s,  c }
		} };
	}

	Mat3 RotY(float a_rad) noexcept
	{
		const float c = std::cos(a_rad);
		const float s = std::sin(a_rad);
		return { {
			{  c, 0.0f, s },
			{ 0.0f, 1.0f, 0.0f },
			{ -s, 0.0f, c }
		} };
	}

	Mat3 RotZ(float a_rad) noexcept
	{
		const float c = std::cos(a_rad);
		const float s = std::sin(a_rad);
		return { {
			{ c, -s, 0.0f },
			{ s,  c, 0.0f },
			{ 0.0f, 0.0f, 1.0f }
		} };
	}

	ColliderSet MakeDefaultColliders()
	{
		ColliderSet col;
		col.head = { true, { 0.0f, 2.47f, 5.18f }, { 6.31f, 7.51f, 6.17f } };
		col.capsules[0] = { true, { 0.0f, -0.5f, -2.5f }, { 0.0f, -1.0f, -11.5f }, 4.3f };   // Neck
		col.capsules[1] = { true, { 0.0f, -1.0f, -13.0f }, { 0.0f, -0.8f, -29.0f }, 7.8f };  // Upper Torso
		col.capsules[3] = { true, { -1.2f, 4.8f, -9.8f }, { -13.5f, 1.8f, -14.8f }, 4.8f };  // L Shoulder
		col.capsules[4] = { true, { 2.4f, 4.4f, -9.8f }, { 13.8f, -2.0f, -14.8f }, 4.8f };   // R Shoulder
		return col;
	}

	AnalyzedHairAsset MakeLongChainAsset()
	{
		AnalyzedHairAsset asset;
		asset.cacheKey = 101;
		asset.regime = HairRegime::kLongRegion;
		GuideChain c;
		c.id = 0;
		c.restNodes = {
			{ 0.0f, -9.5f, 4.0f },
			{ 0.0f, -9.8f, -4.0f },
			{ 0.0f, -10.2f, -12.0f },
			{ 0.0f, -10.5f, -20.0f },
			{ 0.0f, -10.8f, -28.0f }
		};
		for (std::size_t i = 0; i + 1 < c.restNodes.size(); ++i) {
			c.segmentLengths.push_back((c.restNodes[i + 1] - c.restNodes[i]).Length());
		}
		c.nodeStiffness.assign(c.restNodes.size(), 1.0f);
		c.nodeRadius.assign(c.restNodes.size(), 0.75f);
		asset.chains.push_back(std::move(c));
		return asset;
	}

	void Test_Physics_RestPoseEquilibriumAndZeroPop()
	{
		const auto        asset = MakeLongChainAsset();
		const ColliderSet col = MakeDefaultColliders();
		const Transform   headWorld{};

		HairPhysicsInstance sim;
		sim.Initialize(asset, col, headWorld);

		SolverConfig cfg;
		StepTelemetry lastTel{};
		for (int f = 0; f < 90; ++f) {
			lastTel = sim.Step(1.0f / 60.0f, headWorld, col, cfg);
			Require(lastTel.maxTipDisplacement < 0.5f, "Resting hair should not pop outward or sag excessively");
		}
		Require(lastTel.isSleeping, "Stationary resting hair should enter sleep state");
	}

	void Test_Physics_HeadTurnInertiaAndSettle()
	{
		const auto        asset = MakeLongChainAsset();
		const ColliderSet col = MakeDefaultColliders();
		Transform         headWorld{};

		HairPhysicsInstance sim;
		sim.Initialize(asset, col, headWorld);

		SolverConfig cfg;
		// Smooth 45-degree yaw turn over 15 frames
		float peakDisp = 0.0f;
		for (int f = 1; f <= 15; ++f) {
			headWorld.rot = RotZ((45.0f * kPi / 180.0f) * (static_cast<float>(f) / 15.0f));
			const auto tel = sim.Step(1.0f / 60.0f, headWorld, col, cfg);
			peakDisp = (std::max)(peakDisp, tel.maxTipDisplacement);
		}
		Require(peakDisp > 1.0f, "Head turn should produce visible inertial hair lag");

		// Hold still and verify settling back to sleep
		StepTelemetry lastTel{};
		for (int f = 0; f < 180; ++f) {
			lastTel = sim.Step(1.0f / 60.0f, headWorld, col, cfg);
		}
		Require(lastTel.isSleeping, "Hair should settle and sleep after head stops turning");
		Require(lastTel.maxTipDisplacement < 1.0f, "Hair should return near rest pose after settling");
	}

	void Test_Physics_FastSnapTurnAndTeleportStability()
	{
		const auto        asset = MakeLongChainAsset();
		const ColliderSet col = MakeDefaultColliders();
		Transform         headWorld{};

		HairPhysicsInstance sim;
		sim.Initialize(asset, col, headWorld);

		SolverConfig cfg;
		// Instant 180-degree snap turn
		headWorld.rot = RotZ(kPi);
		const auto snapTel = sim.Step(1.0f / 60.0f, headWorld, col, cfg);
		for (const auto& p : sim.GetChainCurrentNodes(0)) {
			Require(p.IsFinite(), "Nodes must remain finite after 180-degree snap turn");
		}
		Require(snapTel.maxTipDisplacement < 40.0f, "Snap turn displacement must remain bounded");

		// Instant 500-unit teleport
		headWorld.pos = { 500.0f, 0.0f, 0.0f };
		const auto tpTel = sim.Step(1.0f / 60.0f, headWorld, col, cfg);
		Require(tpTel.teleportSnapped, "Large position jump must trigger teleport snap");
		Require(tpTel.maxTipDisplacement < 0.01f, "Teleport snap must reset nodes cleanly to rest pose");
	}

	void Test_Physics_CapsuleAndEllipsoidCollisionProjection()
	{
		AnalyzedHairAsset asset;
		asset.cacheKey = 102;
		asset.regime = HairRegime::kLongRegion;
		GuideChain c;
		c.id = 0;
		c.restNodes = {
			{ 0.0f, -9.5f, 4.0f },
			{ 0.0f, -9.8f, -4.0f },
			{ 0.0f, -10.2f, -12.0f },
			{ 0.0f, -10.5f, -20.0f }
		};
		for (std::size_t i = 0; i + 1 < c.restNodes.size(); ++i) {
			c.segmentLengths.push_back((c.restNodes[i + 1] - c.restNodes[i]).Length());
		}
		c.nodeStiffness.assign(c.restNodes.size(), 1.0f);
		c.nodeRadius.assign(c.restNodes.size(), 0.75f);
		asset.chains.push_back(std::move(c));

		ColliderSet col = MakeDefaultColliders();
		Transform   headWorld{};
		HairPhysicsInstance sim;
		sim.Initialize(asset, col, headWorld);

		// Move torso capsule backward into the hair path
		col.capsules[1].a = { 0.0f, -8.5f, -10.0f };
		col.capsules[1].b = { 0.0f, -8.5f, -24.0f };
		col.capsules[1].radius = 8.0f;

		SolverConfig cfg;
		StepTelemetry tel{};
		for (int f = 0; f < 10; ++f) {
			tel = sim.Step(1.0f / 60.0f, headWorld, col, cfg);
		}
		Require(tel.collisionHits > 0, "Moving body capsule into hair should register collision hits");
		const auto& tip = sim.GetChainCurrentNodes(0).back();
		Require(tip.y < -10.5f, "Collision projection should push hair outward (-Y) away from torso capsule");
	}

	void Test_Physics_BundleLinksMaintainCohesion()
	{
		AnalyzedHairAsset asset;
		asset.cacheKey = 103;
		asset.regime = HairRegime::kLongRegion;
		for (int ci = 0; ci < 2; ++ci) {
			GuideChain c;
			c.id = static_cast<std::uint16_t>(ci);
			const float x = (ci == 0) ? -3.0f : 3.0f;
			c.restNodes = {
				{ x, -9.5f, 4.0f },
				{ x, -9.8f, -6.0f },
				{ x, -10.2f, -16.0f },
				{ x, -10.5f, -26.0f }
			};
			for (std::size_t i = 0; i + 1 < c.restNodes.size(); ++i) {
				c.segmentLengths.push_back((c.restNodes[i + 1] - c.restNodes[i]).Length());
			}
			c.nodeStiffness.assign(c.restNodes.size(), 1.0f);
			c.nodeRadius.assign(c.restNodes.size(), 0.75f);
			asset.chains.push_back(std::move(c));
		}
		for (std::uint16_t j = 1; j < 4; ++j) {
			asset.bundleLinks.push_back({ 0, j, 1, j, 6.0f });
		}

		const ColliderSet col = MakeDefaultColliders();
		Transform         headWorld{};
		HairPhysicsInstance sim;
		sim.Initialize(asset, col, headWorld);

		SolverConfig cfg;
		cfg.stiffness = 0.25f;
		cfg.bundleStiffness = 0.85f;
		for (int f = 1; f <= 20; ++f) {
			headWorld.rot = RotZ((35.0f * kPi / 180.0f) * std::sin(static_cast<float>(f) * 0.2f));
			sim.Step(1.0f / 60.0f, headWorld, col, cfg);
		}
		const float tipDist = (sim.GetChainCurrentNodes(0).back() - sim.GetChainCurrentNodes(1).back()).Length();
		Require(std::abs(tipDist - 6.0f) < 2.0f, "Bundle links should preserve lateral spacing between paired chains");
	}

	void Test_Physics_ShortHairShapeHold()
	{
		AnalyzedHairAsset asset;
		asset.cacheKey = 104;
		asset.regime = HairRegime::kShortStrand;
		GuideChain c;
		c.id = 0;
		c.isShortShapeHold = true;
		c.restNodes = {
			{ 0.0f, -8.5f, 5.0f },
			{ 0.0f, -9.2f, -2.0f },
			{ 0.0f, -9.8f, -9.0f }
		};
		for (std::size_t i = 0; i + 1 < c.restNodes.size(); ++i) {
			c.segmentLengths.push_back((c.restNodes[i + 1] - c.restNodes[i]).Length());
		}
		c.nodeStiffness.assign(c.restNodes.size(), 1.0f);
		c.nodeRadius.assign(c.restNodes.size(), 0.75f);
		asset.chains.push_back(std::move(c));

		const ColliderSet col = MakeDefaultColliders();
		Transform         headWorld{};
		HairPhysicsInstance sim;
		sim.Initialize(asset, col, headWorld);

		SolverConfig cfg;
		float        maxDisp = 0.0f;
		for (int f = 1; f <= 20; ++f) {
			headWorld.rot = RotZ((40.0f * kPi / 180.0f) * (static_cast<float>(f) / 20.0f));
			const auto tel = sim.Step(1.0f / 60.0f, headWorld, col, cfg);
			maxDisp = (std::max)(maxDisp, tel.maxTipDisplacement);
		}
		Require(maxDisp > 0.2f && maxDisp < 4.5f, "Short hair should have gentle, bounded shape-preserving motion");
	}

	// Vanilla-length hair (rough hang ~15 units): three shape-hold chains from the crown down past the nape.
	AnalyzedHairAsset MakeVanillaShortAsset()
	{
		AnalyzedHairAsset asset;
		asset.cacheKey = 140;
		asset.regime = HairRegime::kShortStrand;
		const float xs[3] = { -5.5f, 0.0f, 5.5f };
		for (std::uint32_t i = 0; i < 3; ++i) {
			GuideChain c;
			c.id = static_cast<std::uint16_t>(i);
			c.isShortShapeHold = true;
			const float x = xs[i];
			c.restNodes = {
				{ x, -7.8f, 7.0f },
				{ x * 1.05f, -8.9f, 2.0f },
				{ x * 1.10f, -9.4f, -3.0f },
				{ x * 1.12f, -9.6f, -8.0f }
			};
			for (std::size_t k = 0; k + 1 < c.restNodes.size(); ++k) {
				c.segmentLengths.push_back((c.restNodes[k + 1] - c.restNodes[k]).Length());
			}
			c.nodeStiffness = { 1.0f, 0.95f, 0.78f, 0.60f };
			c.nodeRadius.assign(c.restNodes.size(), 0.6f);
			asset.chains.push_back(std::move(c));
		}
		return asset;
	}

	struct ShortResponse
	{
		float turnPeak{ 0.0f };
		float walkPeak{ 0.0f };
		float idleLateStep{ 0.0f };
		bool  sleptAfterTurn{ false };
		bool  finite{ true };
	};

	ShortResponse MeasureVanillaShortResponse(float a_motion)
	{
		ShortResponse r;
		const auto        asset = MakeVanillaShortAsset();
		const ColliderSet col = MakeDefaultColliders();
		SolverConfig      cfg;
		cfg.shortHairMotion = a_motion;

		{
			// 50-degree yaw turn over 12 frames, then hold
			Transform           headWorld{};
			HairPhysicsInstance sim;
			sim.Initialize(asset, col, headWorld);
			StepTelemetry last{};
			for (int f = 1; f <= 12; ++f) {
				headWorld.rot = RotZ((50.0f * kPi / 180.0f) * (static_cast<float>(f) / 12.0f));
				last = sim.Step(1.0f / 60.0f, headWorld, col, cfg);
				r.turnPeak = (std::max)(r.turnPeak, last.maxTipDisplacement);
			}
			for (int f = 0; f < 240; ++f) {
				last = sim.Step(1.0f / 60.0f, headWorld, col, cfg);
				r.turnPeak = (std::max)(r.turnPeak, last.maxTipDisplacement);
				for (std::uint32_t c = 0; c < 3; ++c) {
					for (const auto& n : sim.GetChainCurrentNodes(c)) {
						r.finite = r.finite && n.IsFinite();
					}
				}
			}
			r.sleptAfterTurn = last.isSleeping;
		}
		{
			// Walk start: accelerate forward to 110 u/s with a light vertical bob
			Transform           headWorld{};
			HairPhysicsInstance sim;
			sim.Initialize(asset, col, headWorld);
			float speed = 0.0f;
			for (int f = 1; f <= 90; ++f) {
				const float dt = 1.0f / 60.0f;
				speed = (std::min)(110.0f, speed + 330.0f * dt);
				headWorld.pos.y += speed * dt;
				headWorld.pos.z = 0.6f * std::sin(static_cast<float>(f) * 0.42f);
				const auto tel = sim.Step(dt, headWorld, col, cfg);
				r.walkPeak = (std::max)(r.walkPeak, tel.maxTipDisplacement);
			}
		}
		{
			// Standing idle with breathing sway: hair must stay calm
			Transform           headWorld{};
			HairPhysicsInstance sim;
			sim.Initialize(asset, col, headWorld);
			std::vector<Vec3> prevTips(3);
			for (int f = 0; f < 240; ++f) {
				const float t = static_cast<float>(f) / 60.0f;
				headWorld.pos.z = 0.10f * std::sin(t * 2.0f * kPi * 0.25f);
				headWorld.rot = RotX(0.004f * std::sin(t * 2.0f * kPi * 0.25f));
				sim.Step(1.0f / 60.0f, headWorld, col, cfg);
				for (std::uint32_t c = 0; c < 3; ++c) {
					const Vec3 tip = sim.GetChainCurrentNodes(c).back();
					if (f >= 120) {
						r.idleLateStep = (std::max)(r.idleLateStep, (tip - prevTips[c]).Length());
					}
					prevTips[c] = tip;
				}
			}
		}
		return r;
	}

	void Test_Physics_VanillaShortHairVisibleMotion()
	{
		const ShortResponse hold = MeasureVanillaShortResponse(0.0f);
		const ShortResponse def = MeasureVanillaShortResponse(1.0f);
		const ShortResponse loose = MeasureVanillaShortResponse(2.0f);
		std::printf(
			"    vanilla short hair tip peak (turn/walk) | motion 0: %.2f/%.2f | motion 1: %.2f/%.2f | motion 2: %.2f/%.2f | idle step %.3f/%.3f/%.3f\n",
			hold.turnPeak, hold.walkPeak, def.turnPeak, def.walkPeak, loose.turnPeak, loose.walkPeak,
			hold.idleLateStep, def.idleLateStep, loose.idleLateStep);

		for (const ShortResponse* r : { &hold, &def, &loose }) {
			Require(r->finite, "Short hair nodes must stay finite at every fShortHairMotion");
			Require(r->sleptAfterTurn, "Short hair must settle and sleep after a head turn at every fShortHairMotion");
			Require(r->idleLateStep < 0.05f, "Short hair must stay calm while standing idle at every fShortHairMotion");
		}
		Require(def.turnPeak >= hold.turnPeak * 2.5f, "Default short-hair motion must visibly exceed the old shape hold on head turns");
		Require(def.walkPeak >= hold.walkPeak * 2.5f, "Default short-hair motion must visibly exceed the old shape hold when walking");
		Require(loose.turnPeak > def.turnPeak && loose.walkPeak > def.walkPeak, "fShortHairMotion 2 must move more than the default");
		Require(loose.turnPeak < 9.0f && loose.walkPeak < 9.0f, "Even the loosest short-hair motion must stay bounded");
	}

	struct IdleSway
	{
		float peak{ 0.0f };      // largest render-node offset from rest
		float meanTip{ 0.0f };   // average tip offset from rest
		float maxStep{ 0.0f };   // largest per-frame tip move (smoothness)
		float minSkullSD{ 1e9f };
		bool  finite{ true };
		bool  slept{ false };
	};

	IdleSway MeasureIdleSway(const AnalyzedHairAsset& a_asset, float a_idle, float a_shortMotion = 1.0f)
	{
		IdleSway          r;
		const ColliderSet col = MakeDefaultColliders();
		SolverConfig      cfg;
		cfg.idleMotion = a_idle;
		cfg.shortHairMotion = a_shortMotion;
		Transform           headWorld{};
		HairPhysicsInstance sim;
		sim.Initialize(a_asset, col, headWorld);
		const std::size_t nChains = a_asset.chains.size();
		std::vector<Vec3> prevTips(nChains);
		double            tipSum = 0.0;
		int               tipCount = 0;
		for (int f = 0; f < 60 * 12; ++f) {
			const float t = static_cast<float>(f) / 60.0f;
			headWorld.pos.z = 0.10f * std::sin(t * 2.0f * kPi * 0.25f);  // breathing
			const auto tel = sim.Step(1.0f / 60.0f, headWorld, col, cfg);
			if (f == 60 * 12 - 1) {
				r.slept = tel.isSleeping;
			}
			for (std::size_t c = 0; c < nChains; ++c) {
				const auto& nodes = sim.GetChainCurrentNodes(c);
				const auto& rest = a_asset.chains[c].restNodes;
				for (std::size_t j = 0; j < nodes.size(); ++j) {
					r.finite = r.finite && nodes[j].IsFinite();
					float sd = 0.0f;
					Vec3  n{};
					EvalEllipsoidSignedDist(nodes[j], col.head, sd, n);
					if (j > 0) {
						r.minSkullSD = (std::min)(r.minSkullSD, sd);
					}
				}
				if (f >= 120) {
					const Vec3 tip = nodes.back();
					r.peak = (std::max)(r.peak, (tip - rest.back()).Length());
					tipSum += (tip - rest.back()).Length();
					++tipCount;
					r.maxStep = (std::max)(r.maxStep, (tip - prevTips[c]).Length());
				}
				prevTips[c] = nodes.back();
			}
		}
		r.meanTip = tipCount ? static_cast<float>(tipSum / tipCount) : 0.0f;
		return r;
	}

	void Test_Physics_IdleSwayKeepsRestingHairAlive()
	{
		const auto shortAsset = MakeVanillaShortAsset();
		const auto longAsset = MakeLongChainAsset();
		const IdleSway s0 = MeasureIdleSway(shortAsset, 0.0f);
		const IdleSway s1 = MeasureIdleSway(shortAsset, 1.0f);
		const IdleSway s2 = MeasureIdleSway(shortAsset, 2.0f);
		const IdleSway l1 = MeasureIdleSway(longAsset, 1.0f);
		const IdleSway l2 = MeasureIdleSway(longAsset, 2.0f);
		std::printf(
			"    idle sway tip (mean/peak/maxStep/minSkullSD) | short 0: %.2f/%.2f | short 1: %.2f/%.2f/%.3f/%.2f | short 2: %.2f/%.2f/%.3f | long 1: %.2f/%.2f/%.3f/%.2f | long 2: %.2f/%.2f/%.3f\n",
			s0.meanTip, s0.peak,
			s1.meanTip, s1.peak, s1.maxStep, s1.minSkullSD,
			s2.meanTip, s2.peak, s2.maxStep,
			l1.meanTip, l1.peak, l1.maxStep, l1.minSkullSD,
			l2.meanTip, l2.peak, l2.maxStep);

		Require(s0.meanTip < 0.02f, "With idle sway off, resting hair must stay put");
		for (const IdleSway* r : { &s1, &s2, &l1, &l2 }) {
			Require(r->finite, "Idle sway must keep every node finite");
			Require(!r->slept, "Idle sway must keep resting hair awake");
			Require(r->maxStep < 0.08f, "Idle sway must be smooth (no per-frame jitter)");
			Require(r->minSkullSD > 0.0f, "Idle sway must never push hair into the head");
		}
		Require(s1.meanTip >= 0.5f, "Default idle sway must visibly move vanilla-length hair");
		Require(l1.meanTip >= 0.5f, "Default idle sway must visibly move long hair");
		Require(s2.meanTip > s1.meanTip && l2.meanTip > l1.meanTip, "Stronger fIdleMotion must sway more");
		Require(s1.peak < 4.0f && l1.peak < 4.0f, "Default idle sway must stay subtle");
		Require(s2.peak < 6.0f && l2.peak < 6.0f, "Even the strongest idle sway must stay bounded");
	}

	void Test_Physics_MultiBoneInverseSkinningExactness()
	{
		// Verify L * pDyn + t == pHeadTarget holds for arbitrary weighted Spine2 + Head transforms
		const Vec3 origDyn{ 1.2f, -8.5f, -18.0f };
		Mat3       rHead = RotZ(0.3f);
		Vec3       tHead{ 0.0f, 0.2f, 0.5f };
		Mat3       rSpine = RotZ(-0.25f);
		Vec3       tSpine{ 0.4f, -0.3f, -0.8f };

		const float wHead = 0.35f;
		const float wSpine = 0.65f;
		const Mat3  L = rHead * wHead + rSpine * wSpine;
		const Vec3  t = tHead * wHead + tSpine * wSpine;

		const Vec3 pHeadTarget = L.MulVec(origDyn) + t + Vec3{ 1.5f, -2.0f, 0.4f };
		Mat3       invL{};
		Require(L.TryInvert(invL, 0.05f), "Blended multi-bone linear matrix should invert cleanly");
		const Vec3 pDynSolved = invL.MulVec(pHeadTarget - t);
		const Vec3 pReconstructed = L.MulVec(pDynSolved) + t;
		Require((pReconstructed - pHeadTarget).Length() < 1e-4f, "Inverse skinning must reconstruct exact head-space target");
	}

	void Test_Physics_CurledChainStabilityAndNoOscillation()
	{
		AnalyzedHairAsset asset;
		asset.cacheKey = 105;
		asset.regime = HairRegime::kLongRegion;

		GuideChain c;
		c.id = 0;
		c.isCurled = true;
		for (int i = 0; i < 8; ++i) {
			const float fi = static_cast<float>(i);
			const float ang = fi * 1.35f;  // tight curl turns along descent
			c.restNodes.push_back({
				1.8f * std::cos(ang),
				-9.5f + 1.4f * std::sin(ang),
				4.0f - fi * 3.2f
			});
		}
		for (std::size_t i = 0; i + 1 < c.restNodes.size(); ++i) {
			c.segmentLengths.push_back((c.restNodes[i + 1] - c.restNodes[i]).Length());
		}
		c.nodeStiffness.assign(c.restNodes.size(), 0.9f);
		c.nodeRadius.assign(c.restNodes.size(), 0.7f);
		asset.chains.push_back(std::move(c));

		const ColliderSet col = MakeDefaultColliders();
		Transform         headWorld{};
		HairPhysicsInstance sim;
		sim.Initialize(asset, col, headWorld);

		SolverConfig cfg;
		// Excite curled strand with a brisk head turn
		for (int f = 1; f <= 20; ++f) {
			headWorld.rot = RotZ((60.0f * kPi / 180.0f) * std::sin(static_cast<float>(f) * 0.15f));
			const auto tel = sim.Step(1.0f / 60.0f, headWorld, col, cfg);
			Require(std::isfinite(tel.maxNodeSpeed) && tel.maxNodeSpeed < 500.0f,
				"Curled chain must remain finite and bounded under turn");
		}

		// Hold still and verify tip oscillation decays monotonically without 1-frame buzz
		std::vector<float> tipSpeeds;
		for (int f = 1; f <= 120; ++f) {
			const Vec3 prevTip = sim.GetChainCurrentNodes(0).back();
			sim.Step(1.0f / 60.0f, headWorld, col, cfg);
			const Vec3  currTip = sim.GetChainCurrentNodes(0).back();
			const float disp = (currTip - prevTip).Length();
			Require(std::isfinite(disp), "Curled chain tip position must remain finite");
			if (f >= 60) {
				tipSpeeds.push_back(disp);
			}
		}
		const float lateMax = *std::max_element(tipSpeeds.begin(), tipSpeeds.end());
		Require(lateMax < 0.08f, "Curled chain should settle smoothly with no residual oscillation buzz");
	}

	void Test_Physics_JumpVerticalImpulseAndSkullClamp()
	{
		AnalyzedHairAsset asset = MakeLongChainAsset();
		asset.cacheKey = 106;
		// Pull upper chain nodes slightly closer to crown skull surface
		asset.chains[0].restNodes[0] = { 0.0f, -5.2f, 5.2f };
		asset.chains[0].restNodes[1] = { 0.0f, -6.0f, 0.0f };
		asset.chains[0].segmentLengths.clear();
		for (std::size_t i = 0; i + 1 < asset.chains[0].restNodes.size(); ++i) {
			asset.chains[0].segmentLengths.push_back((asset.chains[0].restNodes[i + 1] - asset.chains[0].restNodes[i]).Length());
		}

		const ColliderSet col = MakeDefaultColliders();
		Transform         headWorld{};
		HairPhysicsInstance sim;
		sim.Initialize(asset, col, headWorld);

		// Compute rest signed distance of node 1 to head ellipsoid
		const auto evalHeadSD = [&](const Vec3& p) {
			const Vec3 d = p - col.head.center;
			const Vec3 q{ d.x / col.head.radii.x, d.y / col.head.radii.y, d.z / col.head.radii.z };
			const float n = q.Length();
			const float avgR = (col.head.radii.x + col.head.radii.y + col.head.radii.z) / 3.0f;
			return (n - 1.0f) * avgR;
		};
		const float restSD1 = evalHeadSD(asset.chains[0].restNodes[1]);

		SolverConfig cfg;
		float        maxUpwardJumpZ = 0.0f;
		// Simulate sharp upward takeoff then sudden downward landing jump in Z
		for (int f = 1; f <= 16; ++f) {
			headWorld.pos.z += (f <= 8) ? 3.5f : -4.5f;  // ~210-270 u/s vertical velocity
			sim.Step(1.0f / 60.0f, headWorld, col, cfg);
			const auto& nodes = sim.GetChainCurrentNodes(0);
			const float zDisp = std::abs(nodes[1].z - asset.chains[0].restNodes[1].z);
			maxUpwardJumpZ = (std::max)(maxUpwardJumpZ, zDisp);
			const float currSD1 = evalHeadSD(nodes[1]);
			Require(currSD1 >= restSD1 - 0.5f,
				"Upper hair node must not collapse deep into skull ellipsoid during vertical jump");
		}
		Require(maxUpwardJumpZ < 2.2f, "Vertical jump Z impulse must remain attenuated near crown/upper hair");
	}

	void Test_Physics_HeadgearInteropPinningAndClear()
	{
		AnalyzedHairAsset asset = MakeLongChainAsset();
		asset.cacheKey = 107;
		asset.referenceHeadVerts = asset.chains[0].restNodes;
		asset.bindings.resize(asset.referenceHeadVerts.size());
		asset.activeVertexIndices.clear();
		for (std::uint32_t i = 0; i < asset.referenceHeadVerts.size(); ++i) {
			auto& b = asset.bindings[i];
			b.chainIdx[0] = 0;
			b.segIdx[0] = (i + 1 < asset.chains[0].restNodes.size()) ? static_cast<std::uint8_t>(i)
			                                                         : static_cast<std::uint8_t>(asset.chains[0].restNodes.size() - 2);
			b.weight[0] = 1.0f;
			b.influenceCount = 1;
			b.pinWeight = (i == 0) ? 1.0f : 0.0f;
			if (i > 0) {
				asset.activeVertexIndices.push_back(i);
			}
		}

		// Fitted pose pulls upper interior vertices (0, 1, 2) inward toward skull, keeps (3, 4) exterior
		std::vector<Vec3> fittedVerts = asset.referenceHeadVerts;
		fittedVerts[1].y += 1.5f;
		fittedVerts[2].y += 1.5f;
		const std::vector<float> vertPins{ 1.0f, 1.0f, 1.0f, 0.0f, 0.0f };

		const EllipsoidCollider helmetShell{ true, { 0.0f, 2.2f, 6.0f }, { 7.4f, 8.8f, 7.6f } };
		const HeadgearOverride  hg = BuildHeadgearOverrideFromPose(
            { { &asset, asset.referenceHeadVerts, fittedVerts, vertPins } }, false, true, helmetShell, -13.0f);

		const ColliderSet col = MakeDefaultColliders();
		Transform         headWorld{};
		HairPhysicsInstance sim;
		sim.Initialize(asset, col, headWorld);
		sim.SetHeadgearOverride(hg, col);
		Require(sim.HasHeadgearOverride(), "Solver should report active headgear override");

		SolverConfig cfg;
		float        maxExteriorDisp = 0.0f;
		for (int f = 1; f <= 30; ++f) {
			headWorld.rot = RotZ((70.0f * kPi / 180.0f) * std::sin(static_cast<float>(f) * 0.12f));
			sim.Step(1.0f / 60.0f, headWorld, col, cfg);
			const auto& nodes = sim.GetChainCurrentNodes(0);
			Require((nodes[1] - fittedVerts[1]).Length() < 1e-4f,
				"Interior pinned node 1 must stay locked at fitted headgear pose");
			Require((nodes[2] - fittedVerts[2]).Length() < 1e-4f,
				"Interior pinned node 2 must stay locked at fitted headgear pose");
			maxExteriorDisp = (std::max)(maxExteriorDisp, (nodes[4] - fittedVerts[4]).Length());
		}
		Require(maxExteriorDisp > 0.25f, "Exterior unpinned hair tip must still swing freely under headgear");

		// Clearing headgear override returns upper nodes to rest pose after settling
		sim.ClearHeadgearOverride(col);
		Require(!sim.HasHeadgearOverride(), "ClearHeadgearOverride must disable override state");
		headWorld = Transform{};
		for (int f = 1; f <= 120; ++f) {
			sim.Step(1.0f / 60.0f, headWorld, col, cfg);
		}
		const auto& settledNodes = sim.GetChainCurrentNodes(0);
		Require((settledNodes[1] - asset.chains[0].restNodes[1]).Length() < 0.15f,
			"Node 1 must relax back toward original rest pose after headgear is cleared");
	}

	void Test_Physics_HeadgearFitOfSeveralMeshesHoldsEveryGuide()
	{
		// Two guides; the second one carries only hair of the second mesh, which the helmet pushes in and holds.
		AnalyzedHairAsset hair = MakeLongChainAsset();
		hair.chains.push_back(hair.chains[0]);
		hair.chains[1].id = 1;
		for (auto& node : hair.chains[1].restNodes) {
			node.x += 8.0f;
		}
		const std::size_t              nodes = hair.chains[0].restNodes.size();
		std::vector<AnalyzedHairAsset> assets(2, hair);
		std::vector<FittedMesh>        meshes(2);
		FittedMesh                     joined;
		for (std::uint16_t c = 0; c < 2; ++c) {
			for (std::size_t i = 0; i < nodes; ++i) {
				VertexBinding b;
				b.chainIdx[0] = c;
				b.segIdx[0] = static_cast<std::uint8_t>((std::min)(i, nodes - 2));
				b.weight[0] = 1.0f;
				b.influenceCount = 1;
				b.pinWeight = 0.0f;
				assets[c].bindings.push_back(b);
				hair.bindings.push_back(b);

				const bool held = c == 1 && i < 3;
				const Vec3 rest = hair.chains[c].restNodes[i];
				for (auto* mesh : { &meshes[c], &joined }) {
					mesh->origHeadVerts.push_back(rest);
					mesh->fittedHeadVerts.push_back(held ? rest + Vec3{ -1.0f, 0.5f, 0.0f } : rest);
					mesh->headgearPins.push_back(held ? 1.0f : 0.0f);
				}
			}
			meshes[c].asset = &assets[c];
		}
		joined.asset = &hair;

		const EllipsoidCollider shell{ true, { 0.0f, 2.2f, 6.0f }, { 7.4f, 8.8f, 7.6f } };
		const auto              ov = BuildHeadgearOverrideFromPose(meshes, false, true, shell, -13.0f);
		Require(ov.active && ov.chainNodePins.size() == 2, "The fit must cover every guide of the hair");
		for (std::size_t i = 0; i < nodes; ++i) {
			const bool held = i < 3;
			Require(ov.chainNodePins[0][i] == 0.0f, "A guide the helmet does not touch must stay free");
			Require(ov.chainNodePins[1][i] == (held ? 1.0f : 0.0f), "The second mesh's hold must reach its guide");
			Require((ov.chainFittedRestNodes[1][i] - meshes[1].fittedHeadVerts[i]).Length() < 1e-4f, "The guide must follow the second mesh's fit");
		}
		const auto whole = BuildHeadgearOverrideFromPose({ joined }, false, true, shell, -13.0f);
		Require(ov.chainNodePins == whole.chainNodePins, "Hair cut into meshes must be held like the same hair in one mesh");
		Require(!BuildHeadgearOverrideFromPose({}, false, true, shell, -13.0f).active, "Without a fitted mesh there is no fit");
	}

	// The front of a head with a nose, in front of the skull ellipsoid.
	float FaceY(float a_x, float a_z) noexcept
	{
		const float nose = 1.6f * std::exp(-(a_x * a_x + (a_z - 1.0f) * (a_z - 1.0f)) / 1.2f);
		return 9.4f - 0.10f * a_x * a_x - 0.03f * (a_z - 4.0f) * (a_z - 4.0f) + nose;
	}

	std::vector<Vec3> MakeHeadVerts()
	{
		std::vector<Vec3> verts;
		for (float z = -5.0f; z <= 10.0f; z += 0.5f) {
			for (float x = -6.0f; x <= 6.0f; x += 0.5f) {
				verts.push_back({ x, FaceY(x, z), z });
				verts.push_back({ x, -FaceY(x, z) + 5.0f, z });  // back of the head
			}
		}
		return verts;
	}

	void Test_Physics_FaceKeepsHairInFrontOfTheSkin()
	{
		Require(BuildFaceSurface({}) == nullptr, "No vertices, no face");
		const auto face = BuildFaceSurface(MakeHeadVerts());
		Require(face != nullptr, "A head must give a face surface");

		for (float z = -3.0f; z <= 8.0f; z += 0.7f) {
			for (float x = -3.0f; x <= 3.0f; x += 0.7f) {
				FaceContact contact;
				Require(EvalFace({ x, FaceY(x, z), z }, *face, contact), "The face must be known everywhere in front");
				Require(std::abs(contact.gap) < 0.35f, "The surface must follow the skin");

				Vec3 p{ x, FaceY(x, z) - 1.0f, z };
				Require(KeepOutOfFace(p, *face, 0.15f), "Hair inside the face must be pushed out");
				Require(EvalFace(p, *face, contact) && contact.gap > (contact.facing > 0.99f ? 0.0f : -0.3f), "Pushed hair must end up in front of the skin");
				Vec3 front{ x, FaceY(x, z) + 1.0f, z };
				Require(!KeepOutOfFace(front, *face, 0.15f), "Hair in front of the skin must be left alone");
			}
		}

		// Rest poses are never moved, wherever the hair lies.
		for (float y = -9.0f; y <= 12.0f; y += 0.5f) {
			for (float x = -7.0f; x <= 7.0f; x += 0.5f) {
				for (float z = -7.0f; z <= 11.0f; z += 1.0f) {
					const Vec3 rest{ x, y, z };
					Vec3       p = rest;
					KeepOutOfFace(p, *face, FaceFloor(rest, *face, 0.15f));
					Require((p - rest).Length() < 1e-3f, "Hair at rest must stay where it was modeled");
				}
			}
		}
		Require(FaceFloor({ 3.0f, -8.0f, 4.0f }, *face, 0.15f) == kNoFaceFloor, "Hair behind the head has nothing to do with the face");
	}

	void Test_Physics_BangsSwingWithinTheirLimitAndStayOffTheFace()
	{
		const auto  asset = AnalyzeHair(ShortFringeHair::Build(nullptr, 1.0f));
		ColliderSet col = MakeDefaultColliders();
		col.face = BuildFaceSurface(MakeHeadVerts());

		const auto swing = [&](float a_motion) {
			HairPhysicsInstance sim;
			Transform           headWorld{};
			sim.Initialize(*asset, col, headWorld);
			SolverConfig cfg;
			cfg.bangMotion = a_motion;
			float farthest = 0.0f;
			float speed = 0.0f;
			for (int f = 1; f <= 240; ++f) {
				// Sprint, stop dead, look around.
				speed += ((f < 60 ? 370.0f : 0.0f) - speed) * 0.15f;
				headWorld.pos.y += speed / 60.0f;
				headWorld.rot = RotZ(f > 120 ? 1.1f * std::sin(static_cast<float>(f - 120) * 0.12f) : 0.0f);
				sim.Step(1.0f / 60.0f, headWorld, col, cfg);
				for (std::size_t c = 0; c < asset->chains.size(); ++c) {
					if (!asset->chains[c].isBangs) {
						continue;
					}
					const auto& rest = asset->chains[c].restNodes;
					const auto& nodes = sim.GetChainCurrentNodes(c);
					Require((nodes[0] - rest[0]).Length() < 1e-3f, "Bangs must stay attached at the hairline");
					for (std::size_t j = 1; j < nodes.size(); ++j) {
						farthest = (std::max)(farthest, (nodes[j] - rest[j]).Length());
						FaceContact contact;
						Require(!EvalFace(nodes[j], *col.face, contact) || contact.facing < 0.9f || contact.gap > -0.05f, "Bangs must not swing into the face");
					}
				}
			}
			for (int f = 0; f < 240; ++f) {
				sim.Step(1.0f / 60.0f, headWorld, col, cfg);
			}
			for (std::size_t c = 0; c < asset->chains.size(); ++c) {
				if (asset->chains[c].isBangs) {
					Require((sim.GetChainCurrentNodes(c).back() - asset->chains[c].restNodes.back()).Length() < 0.6f, "Bangs must come back to their style");
				}
			}
			return farthest;
		};
		const float held = swing(0.3f);
		const float natural = swing(1.0f);
		const float loose = swing(2.0f);
		Require(natural > 0.8f, "Bangs must visibly move");
		Require(natural < 5.0f, "A sudden stop must not throw bangs straight out");
		Require(held < 0.6f * natural && loose > 1.3f * natural, "fBangMotion must scale the swing");
	}

	void Test_Physics_BangsAreHeldUnderHeadgear()
	{
		const auto input = ShortFringeHair::Build();
		const auto asset = AnalyzeHair(input);
		const EllipsoidCollider  shell{ true, { 0.0f, 2.2f, 6.0f }, { 7.4f, 8.8f, 7.6f } };
		const std::vector<float> noPins(input.headVerts.size(), 0.0f);
		const auto               ov = BuildHeadgearOverrideFromPose({ { asset.get(), input.headVerts, input.headVerts, noPins } }, false, true, shell, -13.0f);

		const ColliderSet   col = MakeDefaultColliders();
		HairPhysicsInstance sim;
		Transform           headWorld{};
		sim.Initialize(*asset, col, headWorld);
		sim.SetHeadgearOverride(ov, col);
		for (int f = 1; f <= 90; ++f) {
			headWorld.rot = RotZ(1.1f * std::sin(static_cast<float>(f) * 0.12f));
			sim.Step(1.0f / 60.0f, headWorld, col, SolverConfig{});
		}
		std::size_t bangs = 0;
		for (std::size_t c = 0; c < asset->chains.size(); ++c) {
			if (!asset->chains[c].isBangs) {
				continue;
			}
			++bangs;
			const auto& nodes = sim.GetChainCurrentNodes(c);
			for (std::size_t j = 0; j < nodes.size(); ++j) {
				Require((nodes[j] - ov.chainFittedRestNodes[c][j]).Length() < 1e-3f, "Bangs must hold the fitted shape under headgear");
			}
		}
		Require(bangs > 0, "The test hair must have bangs");
	}

	void Test_Physics_SteadyForwardRunningFrontAndBackHair()
	{
		AnalyzedHairAsset asset;
		asset.cacheKey = 108;
		asset.regime = HairRegime::kLongRegion;

		// Chain 0: Frontal lock (Y > +2)
		GuideChain frontChain;
		frontChain.id = 0;
		frontChain.restNodes = {
			{ -6.0f, 6.5f, 4.0f },
			{ -6.0f, 8.2f, -4.0f },
			{ -6.0f, 9.8f, -12.0f },
			{ -6.0f, 11.4f, -20.0f },
			{ -6.0f, 13.0f, -28.0f }
		};
		for (std::size_t i = 0; i + 1 < frontChain.restNodes.size(); ++i) {
			frontChain.segmentLengths.push_back((frontChain.restNodes[i + 1] - frontChain.restNodes[i]).Length());
		}
		frontChain.nodeStiffness.assign(frontChain.restNodes.size(), 1.0f);
		frontChain.nodeRadius.assign(frontChain.restNodes.size(), 0.75f);
		asset.chains.push_back(std::move(frontChain));

		// Chain 1: Back sheet (Y < 0)
		GuideChain backChain;
		backChain.id = 1;
		backChain.restNodes = {
			{ 0.0f, -9.5f, 4.0f },
			{ 0.0f, -9.8f, -4.0f },
			{ 0.0f, -10.2f, -12.0f },
			{ 0.0f, -10.5f, -20.0f },
			{ 0.0f, -10.8f, -28.0f }
		};
		for (std::size_t i = 0; i + 1 < backChain.restNodes.size(); ++i) {
			backChain.segmentLengths.push_back((backChain.restNodes[i + 1] - backChain.restNodes[i]).Length());
		}
		backChain.nodeStiffness.assign(backChain.restNodes.size(), 1.0f);
		backChain.nodeRadius.assign(backChain.restNodes.size(), 0.75f);
		asset.chains.push_back(std::move(backChain));

		const ColliderSet col = MakeDefaultColliders();
		Transform         headWorld{};
		HairPhysicsInstance sim;
		sim.Initialize(asset, col, headWorld);

		SolverConfig cfg;
		const Vec3   restFrontTip = asset.chains[0].restNodes.back();
		const Vec3   restBackTip = asset.chains[1].restNodes.back();

		// 120 frames (2s @ 60fps) of steady forward running at 370 u/s (+Y)
		for (int f = 1; f <= 120; ++f) {
			headWorld.pos.y += 370.0f / 60.0f;
			sim.Step(1.0f / 60.0f, headWorld, col, cfg);
			for (const auto& p : sim.GetChainCurrentNodes(0)) {
				Require(p.IsFinite(), "Frontal chain nodes must stay finite during forward run");
				Require(p.y > 3.5f, "Frontal hair must stay in front of the face/shoulders during steady running");
			}
		}

		// 60 frames (1s @ 60fps) of sprinting at 500 u/s (+Y)
		for (int f = 1; f <= 60; ++f) {
			headWorld.pos.y += 500.0f / 60.0f;
			sim.Step(1.0f / 60.0f, headWorld, col, cfg);
			for (const auto& p : sim.GetChainCurrentNodes(0)) {
				Require(p.IsFinite(), "Frontal chain nodes must stay finite during sprinting");
				Require(p.y > 3.5f, "Frontal hair must never cross to the back during sprinting");
			}
		}

		const Vec3 frontTipSprint = sim.GetChainCurrentNodes(0).back();
		const Vec3 backTipSprint = sim.GetChainCurrentNodes(1).back();
		Require((restFrontTip.y - frontTipSprint.y) < 5.0f,
			"Frontal hair tip backward sway must remain bounded while sprinting");
		Require(backTipSprint.y < restBackTip.y - 1.5f,
			"Back hair should trail smoothly backward while sprinting");
		Require(backTipSprint.z < -14.0f,
			"Back hair should not fly out horizontally while sprinting");

		// Stop running and hold still for 180 frames -> settle and sleep
		StepTelemetry lastTel{};
		for (int f = 1; f <= 180; ++f) {
			lastTel = sim.Step(1.0f / 60.0f, headWorld, col, cfg);
		}
		Require(lastTel.maxTipDisplacement < 1.0f, "Both chains should settle back near rest pose after stopping");
		Require(lastTel.isSleeping, "Hair should enter sleep after stopping");
	}

	void Test_Physics_FrontalChestDrapedRestAndChestCollision()
	{
		AnalyzedHairAsset asset;
		asset.cacheKey = 109;
		asset.regime = HairRegime::kLongRegion;

		// Forward-sloping frontal lock draped over female chest (like 0Yume / 0XTina / 0WishingTree)
		GuideChain frontChain;
		frontChain.id = 0;
		frontChain.restNodes = {
			{ -5.5f, 6.5f, 4.0f },
			{ -6.0f, 8.8f, -4.0f },
			{ -6.2f, 11.8f, -12.0f },
			{ -6.0f, 14.5f, -20.0f },
			{ -5.8f, 15.0f, -28.0f }
		};
		for (std::size_t i = 0; i + 1 < frontChain.restNodes.size(); ++i) {
			frontChain.segmentLengths.push_back((frontChain.restNodes[i + 1] - frontChain.restNodes[i]).Length());
		}
		frontChain.nodeStiffness.assign(frontChain.restNodes.size(), 1.0f);
		frontChain.nodeRadius.assign(frontChain.restNodes.size(), 0.75f);
		asset.chains.push_back(std::move(frontChain));

		ColliderSet col = MakeDefaultColliders();
		// Front chest capsule (#9): centered forward of Spine2 at Y=+4.4, Z=-18.3, radius=6.5 (front surface ~+10.9)
		col.capsules[9] = { true, { -5.4f, 4.4f, -18.3f }, { 5.4f, 4.4f, -18.3f }, 6.5f };

		Transform           headWorld{};
		HairPhysicsInstance sim;
		sim.Initialize(asset, col, headWorld);

		SolverConfig cfg;
		const Vec3   restTip = asset.chains[0].restNodes.back();

		// 1. Standing completely still: zero inward sag into the chest
		StepTelemetry lastTel{};
		for (int f = 1; f <= 120; ++f) {
			lastTel = sim.Step(1.0f / 60.0f, headWorld, col, cfg);
			const auto& nodes = sim.GetChainCurrentNodes(0);
			Require(nodes[3].y >= asset.chains[0].restNodes[3].y - 0.15f,
				"Chest-draped frontal hair must not sag backward into chest when standing still");
			Require(nodes[4].y >= restTip.y - 0.15f,
				"Frontal hair tip must not sag into chest when standing still");
		}
		Require(lastTel.maxTipDisplacement < 0.15f, "Rest equilibrium should hold chest-draped frontal hair cleanly");
		Require(lastTel.isSleeping, "Stationary chest-draped frontal hair should enter sleep");

		// 2. Idle chest lean / breathing forward (+4.0u in +Y): front chest capsule pushes hair forward
		col.capsules[9].a.y += 4.0f;
		col.capsules[9].b.y += 4.0f;
		StepTelemetry chestTel{};
		for (int f = 1; f <= 20; ++f) {
			chestTel = sim.Step(1.0f / 60.0f, headWorld, col, cfg);
		}
		Require(chestTel.collisionHits > 0, "Forward-leaning front chest capsule should push frontal hair out");
		Require(sim.GetChainCurrentNodes(0)[3].y > asset.chains[0].restNodes[3].y + 0.5f,
			"Frontal hair over chest should be pushed forward when chest leans forward");

		// 3. Head pitches forward 40 deg (looking down): hair drapes forward naturally under tilted gravity
		col.capsules[9].a.y -= 4.0f;
		col.capsules[9].b.y -= 4.0f;
		headWorld.rot = RotX(-40.0f * kPi / 180.0f);
		for (int f = 1; f <= 45; ++f) {
			sim.Step(1.0f / 60.0f, headWorld, col, cfg);
		}
		Require(sim.GetChainCurrentNodes(0).back().y > restTip.y + 1.0f,
			"Looking down should still let tilted gravity drape frontal hair forward");
	}

	ColliderSet MakeFullBodyColliders(float a_torsoYawRad = 0.0f)
	{
		const Mat3 R = RotZ(a_torsoYawRad);
		const Vec3 neck{ 0.0f, -1.1f, -7.3f };
		auto       xform = [&](const Vec3& a_neutral) {
            return neck + R.MulVec(a_neutral - neck);
		};

		ColliderSet col;
		col.head = { true, { -0.01f, 2.47f, 5.18f }, { 6.31f, 7.51f, 6.17f } };
		col.torsoValid = true;
		col.torsoOrigin = neck;
		col.torsoRight = R.MulVec({ 1.0f, 0.0f, 0.0f });
		col.torsoFwd = R.MulVec({ 0.0f, 1.0f, 0.0f });
		col.torsoUp = { 0.0f, 0.0f, 1.0f };

		const float s = 27.6f;
		col.capsules[0] = { true, xform({ 0.0f, -0.4f, -2.6f }), xform({ 0.0f, -1.1f, -12.1f }), 0.16f * s };
		col.capsules[1] = { true, xform({ 0.0f, -1.1f, -13.5f }), xform({ 0.0f, -1.0f, -29.3f }), 0.29f * s };
		col.capsules[2] = { true, xform({ 0.0f, -1.0f, -29.3f }), xform({ 0.0f, 0.1f, -39.1f }), 0.26f * s };
		col.capsules[3] = { true, xform({ -1.7f, 4.6f, -9.8f }), xform({ -13.6f, 0.0f, -14.9f }), 0.18f * s };
		col.capsules[4] = { true, xform({ 1.7f, 4.6f, -9.8f }), xform({ 13.6f, 0.0f, -14.9f }), 0.18f * s };
		col.capsules[5] = { true, xform({ -13.6f, 0.0f, -14.9f }), xform({ -14.0f, 0.0f, -34.3f }), 0.165f * s };
		col.capsules[6] = { true, xform({ 13.6f, 0.0f, -14.9f }), xform({ 14.0f, 0.0f, -34.3f }), 0.165f * s };
		col.capsules[9] = { true, xform({ -5.8f, 5.0f, -18.7f }), xform({ 5.8f, 5.0f, -18.7f }), 0.25f * s };
		col.capsules[12] = { true, xform({ -8.8f, -2.2f, -14.8f }), xform({ 8.8f, -2.2f, -14.8f }), 0.25f * s };
		col.capsules[13] = { true, xform({ -5.5f, 0.0f, -24.5f }), xform({ 5.5f, 0.0f, -24.5f }), 0.25f * s };
		col.capsules[14] = { true, xform({ -1.7f, -1.1f, -10.8f }), xform({ -13.6f, -2.2f, -14.1f }), 0.17f * s };
		col.capsules[15] = { true, xform({ 1.7f, -1.1f, -10.8f }), xform({ 13.6f, -2.2f, -14.1f }), 0.17f * s };
		return col;
	}

	void Test_Physics_BackHairNeverCrossesToFrontUnderDecelAndTorsoTwist()
	{
		AnalyzedHairAsset asset;
		asset.cacheKey = 110;
		asset.regime = HairRegime::kLongRegion;

		auto makeChain = [](std::uint16_t a_id, const std::vector<Vec3>& a_nodes) {
			GuideChain c;
			c.id = a_id;
			c.restNodes = a_nodes;
			for (std::size_t i = 0; i + 1 < c.restNodes.size(); ++i) {
				c.segmentLengths.push_back((c.restNodes[i + 1] - c.restNodes[i]).Length());
			}
			c.nodeStiffness.assign(c.restNodes.size(), 0.75f);
			c.nodeRadius.assign(c.restNodes.size(), 1.5f);
			return c;
		};

		// 0Yume-like 3-chain rig: BackL, BackR (bundled) + FrontR
		asset.chains.push_back(makeChain(0, {
			{ 4.8f, -9.2f, 4.0f }, { 5.0f, -9.6f, -4.0f }, { 5.2f, -10.0f, -12.0f },
			{ 5.4f, -10.4f, -20.0f }, { 5.5f, -10.8f, -28.0f }
		}));
		asset.chains.push_back(makeChain(1, {
			{ -4.8f, -9.2f, 4.0f }, { -5.0f, -9.6f, -4.0f }, { -5.2f, -10.0f, -12.0f },
			{ -5.4f, -10.4f, -20.0f }, { -5.5f, -10.8f, -28.0f }
		}));
		asset.chains.push_back(makeChain(2, {
			{ -5.5f, 6.5f, 4.0f }, { -6.0f, 8.8f, -4.0f }, { -6.2f, 11.8f, -12.0f },
			{ -6.0f, 14.5f, -20.0f }, { -5.8f, 15.0f, -28.0f }
		}));
		for (std::uint16_t j = 1; j < 5; ++j) {
			const float d = (asset.chains[0].restNodes[j] - asset.chains[1].restNodes[j]).Length();
			asset.bundleLinks.push_back({ 0, j, 1, j, d });
		}

		const ColliderSet neutralCol = MakeFullBodyColliders(0.0f);
		Transform         headWorld{};
		HairPhysicsInstance sim;
		sim.Initialize(asset, neutralCol, headWorld);
		SolverConfig cfg;

		// (a) Sprint forward at 500 u/s for 60 frames, then sudden full stop for 90 frames
		for (int f = 1; f <= 60; ++f) {
			headWorld.pos.y += 500.0f / 60.0f;
			sim.Step(1.0f / 60.0f, headWorld, neutralCol, cfg);
		}
		for (int f = 1; f <= 90; ++f) {
			sim.Step(1.0f / 60.0f, headWorld, neutralCol, cfg);
			for (std::size_t ci = 0; ci < 2; ++ci) {
				for (std::size_t j = 1; j < 5; ++j) {
					const auto& p = sim.GetChainCurrentNodes(ci)[j];
					Require(p.y < -1.5f, "Back hair must not surge to the front on sudden stop from sprint");
				}
			}
		}

		// (b) Run backward at -260 u/s for 60 frames
		for (int f = 1; f <= 60; ++f) {
			headWorld.pos.y -= 260.0f / 60.0f;
			sim.Step(1.0f / 60.0f, headWorld, neutralCol, cfg);
			for (std::size_t ci = 0; ci < 2; ++ci) {
				for (std::size_t j = 1; j < 5; ++j) {
					const auto& p = sim.GetChainCurrentNodes(ci)[j];
					Require(p.y < -1.5f, "Back hair must stay behind torso when walking/running backward");
				}
			}
		}

		// (c) Extreme 55-deg head/torso twist where shoulder sweeps backward into back hair
		for (int f = 1; f <= 45; ++f) {
			const float yaw = (-55.0f * kPi / 180.0f) * (static_cast<float>(f) / 45.0f);
			const ColliderSet twistedCol = MakeFullBodyColliders(yaw);
			headWorld.rot = RotZ(-yaw);
			sim.Step(1.0f / 60.0f, headWorld, twistedCol, cfg);
			for (std::size_t ci = 0; ci < 2; ++ci) {
				for (std::size_t j = 2; j < 5; ++j) {
					const auto& p = sim.GetChainCurrentNodes(ci)[j];
					const float fwd = (p - twistedCol.torsoOrigin).Dot(twistedCol.torsoFwd);
					Require(fwd <= 0.35f, "Twisting shoulder must keep back hair behind torso, never eject to front");
				}
			}
		}

		// (d) Look down 50 deg: back hair stays behind torso while front hair still drapes forward
		headWorld.rot = RotX(-50.0f * kPi / 180.0f);
		for (int f = 1; f <= 45; ++f) {
			sim.Step(1.0f / 60.0f, headWorld, neutralCol, cfg);
		}
		for (std::size_t ci = 0; ci < 2; ++ci) {
			for (std::size_t j = 2; j < 5; ++j) {
				const auto& p = sim.GetChainCurrentNodes(ci)[j];
				const float fwd = (p - neutralCol.torsoOrigin).Dot(neutralCol.torsoFwd);
				Require(fwd <= 0.35f, "Looking down must not plunge back hair through torso to the front");
			}
		}
		Require(sim.GetChainCurrentNodes(2).back().y > asset.chains[2].restNodes.back().y + 0.5f,
			"Front hair should still drape forward when looking down");
	}

	void Test_Physics_ShortStrandMultiChainNoStandingJiggle()
	{
		// 0Wonderland-like ShortStrand rig: 20 chains, 5 curls, child chains (including out-of-order parent), 36 bundle links
		AnalyzedHairAsset asset;
		asset.cacheKey = 111;
		asset.regime = HairRegime::kShortStrand;

		for (int i = 0; i < 20; ++i) {
			GuideChain c;
			c.id = static_cast<std::uint16_t>(i);
			c.isShortShapeHold = true;
			c.isCurled = (i % 4 == 0);
			const float ang = -0.35f * kPi + (static_cast<float>(i) / 19.0f) * 1.70f * kPi;
			const float rx = 9.8f;
			const float ry = 10.2f;
			for (int j = 0; j < 5; ++j) {
				const float fj = static_cast<float>(j);
				const float curlOff = c.isCurled ? (0.9f * std::sin(fj * 1.4f)) : 0.0f;
				const float x = -rx * std::cos(ang) + curlOff;
				const float y = -ry * std::sin(ang) + 0.6f + (c.isCurled ? 0.6f * std::cos(fj * 1.4f) : 0.0f);
				const float z = 5.0f - fj * 6.5f;
				c.restNodes.push_back({ x, y, z });
			}
			for (std::size_t j = 0; j + 1 < c.restNodes.size(); ++j) {
				c.segmentLengths.push_back((c.restNodes[j + 1] - c.restNodes[j]).Length());
			}
			c.nodeStiffness.assign(c.restNodes.size(), 0.85f);
			c.nodeRadius.assign(c.restNodes.size(), 1.5f);
			// Add a couple of child chains (including one whose parent has a higher index to verify topological sort)
			if (i == 2) {
				c.parentChain = 5;
				c.parentNodeIndex = 1;
			} else if (i == 12) {
				c.parentChain = 11;
				c.parentNodeIndex = 1;
			}
			asset.chains.push_back(std::move(c));
		}

		for (int i = 0; i < 18 && asset.bundleLinks.size() < 36; ++i) {
			if (i == 2 || i == 12) {
				continue;
			}
			for (std::uint16_t j = 1; j < 5 && asset.bundleLinks.size() < 36; ++j) {
				const float d = (asset.chains[i].restNodes[j] - asset.chains[i + 1].restNodes[j]).Length();
				if (d >= 0.5f && d <= 8.0f) {
					asset.bundleLinks.push_back({ static_cast<std::uint16_t>(i), j, static_cast<std::uint16_t>(i + 1), j, d });
				}
			}
		}

		const ColliderSet neutralCol = MakeFullBodyColliders(0.0f);
		Transform         headWorld{};
		HairPhysicsInstance sim;
		sim.Initialize(asset, neutralCol, headWorld);
		SolverConfig cfg;

		// Simulate 180 frames of Skyrim standing-still idle breathing + slight contrapposto twist + variable dt jitter
		std::vector<Vec3> prevTips(asset.chains.size());
		for (std::size_t ci = 0; ci < asset.chains.size(); ++ci) {
			prevTips[ci] = sim.GetChainCurrentNodes(ci).back();
		}

		float maxLateStep = 0.0f;
		float sumLateStep = 0.0f;
		int   lateSamples = 0;
		for (int f = 1; f <= 180; ++f) {
			const float t = static_cast<float>(f) / 60.0f;
			const float dt = (f % 3 == 0) ? 0.013f : ((f % 3 == 1) ? 0.020f : 0.0167f);
			headWorld.pos = { 0.06f * std::sin(t * 1.4f), 0.05f * std::cos(t * 1.1f), 0.14f * std::sin(t * 2.1f) };
			headWorld.rot = RotZ(0.02f * std::sin(t * 1.3f)).MulMat(RotX(0.015f * std::sin(t * 2.1f)));
			const ColliderSet liveCol = MakeFullBodyColliders(0.10f + 0.02f * std::sin(t * 1.5f));
			sim.Step(dt, headWorld, liveCol, cfg);

			for (std::size_t ci = 0; ci < asset.chains.size(); ++ci) {
				const Vec3 tip = sim.GetChainCurrentNodes(ci).back();
				Require(tip.IsFinite(), "ShortStrand nodes must stay finite during standing idle");
				const float step = (tip - prevTips[ci]).Length();
				prevTips[ci] = tip;
				if (f >= 60) {
					maxLateStep = (std::max)(maxLateStep, step);
					sumLateStep += step;
					++lateSamples;
				}
			}
		}
		const float meanLateStep = sumLateStep / static_cast<float>((std::max)(1, lateSamples));
		Require(maxLateStep < 0.08f, "ShortStrand multi-chain hair must not jiggle while standing still in idle breathing");
		Require(meanLateStep < 0.02f, "ShortStrand average standing idle tip motion must remain calm and smooth");

		// Hold completely stationary -> must settle cleanly into sleep
		const ColliderSet holdCol = MakeFullBodyColliders(0.10f);
		StepTelemetry     lastTel{};
		for (int f = 1; f <= 90; ++f) {
			lastTel = sim.Step(1.0f / 60.0f, headWorld, holdCol, cfg);
		}
		Require(lastTel.isSleeping, "ShortStrand multi-chain hair must enter sleep when standing completely still");
	}

	void Test_Physics_DirectionalBodyProjectionNoClipping()
	{
		const ColliderSet col = MakeFullBodyColliders(0.0f);

		// 1. Verify shoulder-blade / upper-back coverage (no hole at x=-9, y=-4, z=-16)
		float minUpperBackSD = 100.0f;
		for (std::size_t c = 0; c < ColliderSet::kMaxCapsules; ++c) {
			if (!col.capsules[c].valid) continue;
			float sd = 100.0f;
			Vec3  nrm{};
			EvalCapsuleSignedDist({ -9.0f, -4.0f, -16.0f }, col.capsules[c], sd, nrm);
			minUpperBackSD = (std::min)(minUpperBackSD, sd);
		}
		Require(minUpperBackSD < 0.0f, "Upper-back / shoulder-blade region must be covered by body colliders");

		// 2. Verify directional back-side ejection: back point deep past torso axis (+Y side) exits out the BACK (-Y)
		Vec3 backPt{ -3.0f, +2.0f, -18.0f };
		Vec3 pushN{};
		const bool hitBack = ProjectPointOutsideCapsuleDirectional(
			backPt, col.capsules[1], 0.35f, -1, true, col.torsoFwd, &pushN);
		Require(hitBack, "Back point inside torso must trigger directional projection");
		Require(pushN.y < -0.5f, "Back point must be ejected backward (-Y), never forward");
		float sdAfterBack = 0.0f;
		Vec3  nAfterBack{};
		EvalCapsuleSignedDist(backPt, col.capsules[1], sdAfterBack, nAfterBack);
		Require(sdAfterBack >= 0.30f, "Directional back exit must place point cleanly outside capsule radius + margin");
		Require(backPt.y < -5.5f, "Back point must land behind the torso back surface");

		// 3. Verify directional front-side ejection: front point past chest axis (-Y side) exits out the FRONT (+Y)
		Vec3 frontPt{ -3.0f, +3.0f, -18.7f };
		const bool hitFront = ProjectPointOutsideCapsuleDirectional(
			frontPt, col.capsules[9], 0.35f, +1, true, col.torsoFwd, &pushN);
		Require(hitFront, "Front point inside chest must trigger directional projection");
		Require(pushN.y > 0.5f, "Front point must be ejected forward (+Y), never backward");
		Require(frontPt.y > 10.5f, "Front point must land cleanly in front of the chest surface");
	}

	void Test_Physics_ShortStrandWalkStartNoCrownParting()
	{
		// Adjacent back-of-head ShortStrand chains starting high on the crown (z=+11, node 1 at z=+5 on skull)
		AnalyzedHairAsset asset;
		asset.cacheKey = 112;
		asset.regime = HairRegime::kShortStrand;

		for (int ci = 0; ci < 2; ++ci) {
			GuideChain c;
			c.id = static_cast<std::uint16_t>(ci);
			c.isShortShapeHold = true;
			const float x = (ci == 0) ? -2.2f : 2.2f;
			c.restNodes = {
				{ x, -6.4f, 11.0f },
				{ x, -7.2f, 5.0f },
				{ x, -8.2f, -1.0f },
				{ x, -8.8f, -7.5f },
				{ x, -9.2f, -14.0f }
			};
			for (std::size_t i = 0; i + 1 < c.restNodes.size(); ++i) {
				c.segmentLengths.push_back((c.restNodes[i + 1] - c.restNodes[i]).Length());
			}
			c.nodeStiffness.assign(c.restNodes.size(), 0.85f);
			c.nodeRadius.assign(c.restNodes.size(), 1.5f);
			asset.chains.push_back(std::move(c));
		}

		const ColliderSet col = MakeFullBodyColliders(0.0f);
		Transform         headWorld{};
		HairPhysicsInstance sim;
		sim.Initialize(asset, col, headWorld);
		SolverConfig cfg;

		const float restGap1 = (asset.chains[0].restNodes[1] - asset.chains[1].restNodes[1]).Length();
		float       maxCrownDisp = 0.0f;
		float       maxCrownGapDelta = 0.0f;
		float       maxTipDisp = 0.0f;

		// Abrupt start of walk/run forward (+220 u/s in +Y) with slight yaw sway
		for (int f = 1; f <= 30; ++f) {
			headWorld.pos.y += 220.0f / 60.0f;
			headWorld.rot = RotZ(0.12f * std::sin(static_cast<float>(f) * 0.25f));
			sim.Step(1.0f / 60.0f, headWorld, col, cfg);

			const Vec3& n0 = sim.GetChainCurrentNodes(0)[1];
			const Vec3& n1 = sim.GetChainCurrentNodes(1)[1];
			maxCrownDisp = (std::max)(maxCrownDisp, (n0 - asset.chains[0].restNodes[1]).Length());
			maxCrownDisp = (std::max)(maxCrownDisp, (n1 - asset.chains[1].restNodes[1]).Length());
			maxCrownGapDelta = (std::max)(maxCrownGapDelta, std::abs((n0 - n1).Length() - restGap1));
			maxTipDisp = (std::max)(maxTipDisp, (sim.GetChainCurrentNodes(0).back() - asset.chains[0].restNodes.back()).Length());
		}

		Require(maxCrownDisp < 0.15f, "Upper crown node (z=+5) must stay locked on skull at walk start");
		Require(maxCrownGapDelta < 0.15f, "Adjacent crown strands must not part open to reveal bald scalp at walk start");
		Require(maxTipDisp > 0.35f, "Lower hanging hair tips below the crown must still swing naturally at walk start");
	}

	ColliderSet MakeBodySurfaceColliders(
		float a_frontChestR,
		float a_backPlateR,
		float a_sideR,
		float a_pauldronR,
		float a_spineBendBackY = 0.0f)
	{
		ColliderSet col;
		col.head = { true, { -0.01f, 2.47f, 5.18f }, { 6.31f, 7.51f, 6.17f } };
		col.torsoValid = true;
		col.torsoOrigin = { 0.0f, -1.1f, -7.3f };

		const Vec3 spine2 = { 0.0f, -1.1f + a_spineBendBackY, -29.3f };
		const Vec3 up = (col.torsoOrigin - spine2).Normalized();
		const Vec3 right{ 1.0f, 0.0f, 0.0f };
		const Vec3 fwd = up.Cross(right).Normalized();
		col.torsoRight = right;
		col.torsoFwd = fwd;
		col.torsoUp = up;

		auto& grid = col.torsoSurface;
		grid.valid = true;
		grid.activeZMin = -44.0f;
		grid.activeZMax = 1.0f;
		grid.centerX.fill(0.0f);
		grid.centerY.fill(0.0f);

		// Populate articulated spine centerline curvature below Spine2
		for (std::size_t r = 0; r < TorsoSurfaceGrid::kZRows; ++r) {
			const float zRow = TorsoSurfaceGrid::kZMin + static_cast<float>(r) * TorsoSurfaceGrid::kZStep;
			if (zRow < -22.0f) {
				const float tLow = std::clamp((-22.0f - zRow) / 22.0f, 0.0f, 1.0f);
				grid.centerY[r] = tLow * (-a_spineBendBackY * 0.25f);
			}
		}

		float maxR = 0.0f;
		for (std::size_t r = 0; r < TorsoSurfaceGrid::kZRows; ++r) {
			const float zRow = TorsoSurfaceGrid::kZMin + static_cast<float>(r) * TorsoSurfaceGrid::kZStep;
			if (zRow < grid.activeZMin || zRow > grid.activeZMax) {
				for (std::size_t c = 0; c < TorsoSurfaceGrid::kThetaCols; ++c) {
					grid.radii[r * TorsoSurfaceGrid::kThetaCols + c] = 0.0f;
				}
				continue;
			}
			// Taper smoothly into neck at top (zRow > -4)
			const float neckTaper = (zRow > -4.0f) ? std::clamp(1.0f - (zRow + 4.0f) / 7.0f, 0.35f, 1.0f) : 1.0f;
			// Bust/cuirass bulge peaks around zRow = -12..-18
			const float chestBoost = std::exp(-((zRow + 14.0f) * (zRow + 14.0f)) / 72.0f);
			for (std::size_t c = 0; c < TorsoSurfaceGrid::kThetaCols; ++c) {
				const float theta = -kPi + (static_cast<float>(c) + 0.5f) * (2.0f * kPi / static_cast<float>(TorsoSurfaceGrid::kThetaCols));
				const float cs = std::cos(theta);
				const float sn = std::sin(theta);
				const float fBase = (sn >= 0.0f) ? (a_frontChestR * (0.82f + 0.18f * chestBoost)) : a_backPlateR;
				const float rx = a_sideR * neckTaper;
				const float ry = fBase * neckTaper;
				const float rad = (rx * ry) / std::sqrt((ry * cs) * (ry * cs) + (rx * sn) * (rx * sn));
				grid.radii[r * TorsoSurfaceGrid::kThetaCols + c] = rad;
				maxR = (std::max)(maxR, rad);
			}
		}
		grid.maxRadius = maxR;

		// Fitted neck + fitted L/R pauldron & deltoid domes
		col.capsules[0] = { true, { 0.0f, -0.4f, -2.6f }, { 0.0f, -1.1f, -12.1f }, 4.0f, true };
		const Vec3 lArm = col.torsoOrigin + right * (-13.6f) + up * (-7.6f);
		const Vec3 rArm = col.torsoOrigin + right * (13.6f) + up * (-7.6f);
		col.capsules[16] = { true, lArm - up * 0.8f, lArm + up * 0.8f, a_pauldronR, true };
		col.capsules[17] = { true, rArm - up * 0.8f, rArm + up * 0.8f, a_pauldronR, true };
		return col;
	}

	void Test_Physics_BackHairDistanceSettlesHairOnTheLiveBack()
	{
		AnalyzedHairAsset asset;
		asset.cacheKey = 114;
		asset.regime = HairRegime::kLongRegion;
		const auto addChain = [&](const std::vector<Vec3>& a_nodes) {
			GuideChain c;
			c.id = static_cast<std::uint16_t>(asset.chains.size());
			c.restNodes = a_nodes;
			for (std::size_t i = 0; i + 1 < a_nodes.size(); ++i) {
				c.segmentLengths.push_back((a_nodes[i + 1] - a_nodes[i]).Length());
			}
			c.nodeStiffness.assign(a_nodes.size(), 0.75f);
			c.nodeRadius.assign(a_nodes.size(), 1.0f);
			c.nodeBodyReach.assign(a_nodes.size(), 0.5f);
			asset.chains.push_back(c);
		};
		addChain({ { 0.0f, -7.0f, 2.0f }, { 0.0f, -10.0f, -5.0f }, { 0.0f, -12.0f, -12.0f }, { 0.0f, -13.0f, -20.0f }, { 0.0f, -13.5f, -27.0f } });
		addChain({ { -4.0f, 6.5f, 4.0f }, { -4.2f, 9.0f, -4.0f }, { -4.4f, 13.0f, -12.0f }, { -4.4f, 14.0f, -20.0f } });

		// Modeled around an upright back; in the game the back sits further forward under the head.
		const ColliderSet modeled = MakeBodySurfaceColliders(9.0f, 8.0f, 11.0f, 3.0f);
		const ColliderSet live = MakeBodySurfaceColliders(9.0f, 8.0f, 11.0f, 3.0f, 6.0f);

		struct Result
		{
			float             gap{ 0.0f };      // smallest distance of the lower back nodes to the body
			float             farthest{ 0.0f }; // largest
			std::vector<Vec3> back;
			std::vector<Vec3> front;
		};
		const auto settle = [&](float a_distance, float a_margin = 0.40f, float a_pin = 0.0f) {
			HairPhysicsInstance sim;
			const Transform     headWorld{};
			sim.Initialize(asset, modeled, headWorld, a_margin);
			if (a_pin > 0.0f) {
				HeadgearOverride ov;
				ov.active = true;
				for (const auto& c : asset.chains) {
					ov.chainNodePins.emplace_back(c.restNodes.size(), a_pin);
					ov.chainFittedRestNodes.push_back(c.restNodes);
				}
				sim.SetHeadgearOverride(ov, live);
			}
			SolverConfig cfg;
			cfg.collisionMargin = a_margin;
			cfg.backHairDistance = a_distance;
			for (int f = 0; f < 360; ++f) {
				sim.Step(1.0f / 60.0f, headWorld, live, cfg);
			}
			Result r{ 100.0f, 0.0f, sim.GetChainCurrentNodes(0), sim.GetChainCurrentNodes(1) };
			for (std::size_t j = 2; j < r.back.size(); ++j) {
				float dist = 0.0f;
				Vec3  nrm{};
				Require(EvalTorsoSurfaceSignedDist(r.back[j], live, dist, nrm), "Back nodes must be beside the torso");
				r.gap = (std::min)(r.gap, dist);
				r.farthest = (std::max)(r.farthest, dist);
			}
			return r;
		};

		const Result asModeled = settle(1.0f);
		const Result half = settle(0.5f);
		const Result resting = settle(0.0f);
		for (std::size_t j = 0; j < asModeled.back.size(); ++j) {
			Require((asModeled.back[j] - asset.chains[0].restNodes[j]).Length() < 0.3f, "At 1 back hair must keep the shape it was modeled with");
		}
		Require(asModeled.farthest > 5.0f, "The test needs a gap to close");
		Require(half.farthest < asModeled.farthest - 1.0f && resting.farthest < half.farthest - 1.0f, "Lower values must bring back hair closer");
		Require(resting.farthest < 3.0f, "At 0 back hair must rest on the back");
		Require(resting.gap > 0.40f, "Resting hair must still clear the body");
		Require((settle(1.0f, 0.0f).back.back() - asModeled.back.back()).Length() < 0.1f, "The gap must not come from the collision margin");

		for (std::size_t j = 0; j < resting.front.size(); ++j) {
			Require((resting.front[j] - asModeled.front[j]).Length() < 0.05f, "Hair in front must not change");
		}
		for (std::size_t s = 0; s + 1 < resting.back.size(); ++s) {
			const float len = (resting.back[s + 1] - resting.back[s]).Length();
			Require(std::abs(len - asset.chains[0].segmentLengths[s]) < 0.05f * len, "Settling must not stretch the hair");
		}
		const Result fitted = settle(0.0f, 0.40f, 1.0f);
		for (std::size_t j = 0; j < fitted.back.size(); ++j) {
			Require((fitted.back[j] - asset.chains[0].restNodes[j]).Length() < 1e-3f, "Hair held by headgear must not settle");
		}
	}

	void Test_Physics_TorsoSurfaceGridAndArmorDrapeNoClipping()
	{
		AnalyzedHairAsset asset;
		asset.cacheKey = 113;
		asset.regime = HairRegime::kLongRegion;

		auto makeChain = [](std::uint16_t a_id, const std::vector<Vec3>& a_nodes) {
			GuideChain c;
			c.id = a_id;
			c.restNodes = a_nodes;
			for (std::size_t i = 0; i + 1 < c.restNodes.size(); ++i) {
				c.segmentLengths.push_back((c.restNodes[i + 1] - c.restNodes[i]).Length());
			}
			c.nodeStiffness.assign(c.restNodes.size(), 0.75f);
			c.nodeRadius.assign(c.restNodes.size(), 1.0f);
			return c;
		};

		// Bind-pose hair sculpted for a slim naked body (all 3 chains intersect the bulky armor!)
		asset.chains.push_back(makeChain(0, {
			{ -4.0f, 6.5f, 4.0f }, { -4.2f, 8.0f, -4.0f }, { -4.4f, 10.2f, -12.0f },
			{ -4.4f, 11.2f, -20.0f }, { -4.4f, 11.2f, -28.0f }
		}));  // Front chain (starts inside bulky y=+14.9 chestplate)
		asset.chains.push_back(makeChain(1, {
			{ 0.0f, -7.2f, 4.0f }, { 0.0f, -7.8f, -4.0f }, { 0.0f, -8.2f, -12.0f },
			{ 0.0f, -8.5f, -20.0f }, { 0.0f, -8.5f, -28.0f }
		}));  // Back chain (starts inside bulky y=-13.6 backplate)
		asset.chains.push_back(makeChain(2, {
			{ -8.5f, -1.0f, 4.0f }, { -10.5f, -1.0f, -4.0f }, { -12.0f, -1.0f, -12.0f },
			{ -12.0f, -1.0f, -20.0f }, { -12.0f, -1.0f, -28.0f }
		}));  // Side chain (starts inside left pauldron)

		// Bulky steel cuirass + backplate + huge pauldrons
		const ColliderSet armorCol = MakeBodySurfaceColliders(16.0f, 12.5f, 11.5f, 8.5f);
		Transform         headWorld{};
		SolverConfig      cfg;
		HairPhysicsInstance sim;
		sim.Initialize(asset, armorCol, headWorld, cfg.collisionMargin);

		// 1. Verify initial draped rest pose is immediately outside armor & preserves segment lengths
		for (std::size_t ci = 0; ci < asset.chains.size(); ++ci) {
			const auto& nodes = sim.GetChainCurrentNodes(ci);
			for (std::size_t j = 2; j < nodes.size(); ++j) {
				float sd = 100.0f;
				Vec3  nrm{};
				Require(EvalTorsoSurfaceSignedDist(nodes[j], armorCol, sd, nrm), "TorsoSurface must evaluate inside torso Z band");
				const float minSD = (j >= 3) ? 0.40f : 0.34f;
				Require(sd >= minSD, "Draped hair chain node must clear bulky torso/chestplate/backplate surface");
			}
			for (std::size_t s = 0; s + 1 < nodes.size(); ++s) {
				const float len = (nodes[s + 1] - nodes[s]).Length();
				const float origLen = asset.chains[ci].segmentLengths[s];
				Require(std::abs(len - origLen) < 1.2f, "Armor draping must preserve approximate segment lengths without stretching");
			}
		}

		// 2. Verify ComputeSegmentTransforms shifts bind-pose hair vertices cleanly OUTSIDE armor
		std::vector<SegmentTransform> segs;
		std::vector<std::uint32_t>    offsets;
		sim.ComputeSegmentTransforms(segs, offsets);
		const Vec3 frontBindPt = asset.chains[0].restNodes[3];
		const Vec3 frontSkinnedPt = segs[offsets[0] + 2].TransformPoint(frontBindPt);
		float      frontSD = 0.0f;
		Vec3       dummyN{};
		Require(EvalTorsoSurfaceSignedDist(frontSkinnedPt, armorCol, frontSD, dummyN), "Front skinned pt in torso band");
		Require(frontSD >= 0.40f && frontSkinnedPt.y > frontBindPt.y + 1.5f && (frontSkinnedPt - frontBindPt).Length() > 2.0f,
			"Segment transforms must lift entire bind-pose front hair sheet cleanly outside bulky chestplate");

		const Vec3 backBindPt = asset.chains[1].restNodes[3];
		const Vec3 backSkinnedPt = segs[offsets[1] + 2].TransformPoint(backBindPt);
		float      backSD = 0.0f;
		Require(EvalTorsoSurfaceSignedDist(backSkinnedPt, armorCol, backSD, dummyN), "Back skinned pt in torso band");
		Require(backSD >= 0.40f && backSkinnedPt.y < backBindPt.y - 3.0f,
			"Segment transforms must lift entire bind-pose back hair sheet cleanly behind bulky backplate");

		// 3. Standing completely still over bulky armor: zero jiggle and settles cleanly into sleep
		std::vector<Vec3> prevTips(asset.chains.size());
		for (std::size_t ci = 0; ci < asset.chains.size(); ++ci) {
			prevTips[ci] = sim.GetChainCurrentNodes(ci).back();
		}
		float         maxLateStep = 0.0f;
		StepTelemetry lastTel{};
		for (int f = 1; f <= 120; ++f) {
			lastTel = sim.Step(1.0f / 60.0f, headWorld, armorCol, cfg);
			for (std::size_t ci = 0; ci < asset.chains.size(); ++ci) {
				const Vec3 tip = sim.GetChainCurrentNodes(ci).back();
				if (f >= 40) {
					maxLateStep = (std::max)(maxLateStep, (tip - prevTips[ci]).Length());
				}
				prevTips[ci] = tip;
			}
		}
		Require(maxLateStep < 0.02f, "Armor-draped hair must not jiggle when standing still");
		Require(lastTel.isSleeping, "Armor-draped hair must settle cleanly into sleep");
	}

	void Test_Physics_ArmorEquipUnequipLiveTransition()
	{
		AnalyzedHairAsset asset;
		asset.cacheKey = 114;
		asset.regime = HairRegime::kLongRegion;

		auto makeChain = [](std::uint16_t a_id, const std::vector<Vec3>& a_nodes) {
			GuideChain c;
			c.id = a_id;
			c.restNodes = a_nodes;
			for (std::size_t i = 0; i + 1 < c.restNodes.size(); ++i) {
				c.segmentLengths.push_back((c.restNodes[i + 1] - c.restNodes[i]).Length());
			}
			c.nodeStiffness.assign(c.restNodes.size(), 0.75f);
			c.nodeRadius.assign(c.restNodes.size(), 0.9f);
			return c;
		};

		asset.chains.push_back(makeChain(0, {
			{ -3.5f, 7.0f, 4.0f }, { -3.5f, 9.5f, -4.0f }, { -3.5f, 11.5f, -12.0f },
			{ -3.5f, 12.2f, -20.0f }, { -3.5f, 12.2f, -28.0f }
		}));
		asset.chains.push_back(makeChain(1, {
			{ 0.0f, -8.5f, 4.0f }, { 0.0f, -9.2f, -4.0f }, { 0.0f, -9.8f, -12.0f },
			{ 0.0f, -10.2f, -20.0f }, { 0.0f, -10.2f, -28.0f }
		}));

		const ColliderSet slimNakedCol = MakeBodySurfaceColliders(10.0f, 7.5f, 9.0f, 4.2f);
		const ColliderSet bulkyArmorCol = MakeBodySurfaceColliders(16.0f, 13.0f, 12.0f, 9.0f);

		Transform           headWorld{};
		SolverConfig        cfg;
		HairPhysicsInstance sim;
		sim.Initialize(asset, slimNakedCol, headWorld, cfg.collisionMargin);

		// 1. Standing still naked -> stays right at bind pose and sleeps
		StepTelemetry tel{};
		for (int f = 1; f <= 90; ++f) {
			tel = sim.Step(1.0f / 60.0f, headWorld, slimNakedCol, cfg);
		}
		Require(tel.isSleeping, "Naked standing hair should enter sleep");
		Require(std::abs(sim.GetChainCurrentNodes(0)[3].y - 12.2f) < 0.35f, "Slim naked body should not float front hair outward");
		Require(std::abs(sim.GetChainCurrentNodes(1)[3].y - (-10.2f)) < 0.35f, "Slim naked body should not float back hair outward");

		// 2. Equip bulky armor live -> wakes, smoothly drapes OUTSIDE armor, settles to sleep
		sim.UpdateBodyColliders(bulkyArmorCol, cfg.collisionMargin);
		for (int f = 1; f <= 120; ++f) {
			tel = sim.Step(1.0f / 60.0f, headWorld, bulkyArmorCol, cfg);
		}
		Require(tel.isSleeping, "Hair should settle to sleep after equipping bulky armor");
		float frontArmorSD = 0.0f, backArmorSD = 0.0f;
		Vec3  dummyArmorN{};
		Require(EvalTorsoSurfaceSignedDist(sim.GetChainCurrentNodes(0)[3], bulkyArmorCol, frontArmorSD, dummyArmorN), "Front node inside torso band");
		Require(EvalTorsoSurfaceSignedDist(sim.GetChainCurrentNodes(1)[3], bulkyArmorCol, backArmorSD, dummyArmorN), "Back node inside torso band");
		Require(frontArmorSD >= 0.40f && sim.GetChainCurrentNodes(0)[3].y > 13.5f,
			"Equipping bulky chestplate must drape front hair cleanly outside chestplate");
		Require(backArmorSD >= 0.40f && sim.GetChainCurrentNodes(1)[3].y < -13.5f,
			"Equipping bulky backplate must drape back hair cleanly outside backplate");

		// 3. Unequip armor back to slim naked body -> smoothly relaxes back down and sleeps
		sim.UpdateBodyColliders(slimNakedCol, cfg.collisionMargin);
		for (int f = 1; f <= 150; ++f) {
			tel = sim.Step(1.0f / 60.0f, headWorld, slimNakedCol, cfg);
		}
		Require(tel.isSleeping, "Hair should settle to sleep after unequipping armor");
		Require(std::abs(sim.GetChainCurrentNodes(0)[3].y - 12.2f) < 0.50f, "Unequipping armor must relax front hair back onto naked chest");
		Require(std::abs(sim.GetChainCurrentNodes(1)[3].y - (-10.2f)) < 0.50f, "Unequipping armor must relax back hair back onto naked back");
	}

	void Test_Physics_ArticulatedSpineBendTorsoSurfaceTracking()
	{
		AnalyzedHairAsset asset = MakeLongChainAsset();
		asset.cacheKey = 115;

		const ColliderSet neutralCol = MakeBodySurfaceColliders(12.5f, 9.0f, 10.5f, 5.0f, 0.0f);
		Transform         headWorld{};
		SolverConfig      cfg;
		HairPhysicsInstance sim;
		sim.Initialize(asset, neutralCol, headWorld, cfg.collisionMargin);

		// Gradually bend torso backward in head space (matching log 23:35:04.091: Spine2 Y shifts by -8.4u)
		for (int f = 1; f <= 45; ++f) {
			const float frac = static_cast<float>(f) / 45.0f;
			const ColliderSet bentCol = MakeBodySurfaceColliders(12.5f, 9.0f, 10.5f, 5.0f, -8.4f * frac);
			sim.Step(1.0f / 60.0f, headWorld, bentCol, cfg);

			const auto& nodes = sim.GetChainCurrentNodes(0);
			for (std::size_t j = 2; j < nodes.size(); ++j) {
				float sd = 100.0f;
				Vec3  nrm{};
				if (EvalTorsoSurfaceSignedDist(nodes[j], bentCol, sd, nrm)) {
					Require(sd >= 0.35f, "Back hair must stay outside articulated bent back surface with zero clipping");
				}
				const float fwdCoord = (nodes[j] - bentCol.torsoOrigin).Dot(bentCol.torsoFwd);
				Require(fwdCoord <= 0.35f, "Bent back surface must push back hair backward, never to the front");
			}
		}
	}

	void Test_Physics_UpperHeadUndeformedOverBulkyArmor()
	{
		// Verify that bulky chest/back/shoulder/pauldron armor deforms ONLY the lower body-contacting segments
		// while leaving Segment 0 and all upper-head/crown hair vertices virtually undeformed (< 0.15u).
		AnalyzedHairAsset asset;
		asset.cacheKey = 116;
		asset.regime = HairRegime::kLongRegion;

		auto makeChain = [](std::uint16_t a_id, bool a_short, const std::vector<Vec3>& a_nodes) {
			GuideChain c;
			c.id = a_id;
			c.isShortShapeHold = a_short;
			c.restNodes = a_nodes;
			for (std::size_t i = 0; i + 1 < c.restNodes.size(); ++i) {
				c.segmentLengths.push_back((c.restNodes[i + 1] - c.restNodes[i]).Length());
			}
			c.nodeStiffness.assign(c.restNodes.size(), 0.75f);
			c.nodeRadius.assign(c.restNodes.size(), 0.9f);
			return c;
		};

		// Long 5-node front + back chains (node 0 at crown z=+10, node 1 at ear/jaw z=-2, nodes 2..4 down torso)
		asset.chains.push_back(makeChain(0, false, {
			{ -4.0f, 6.5f, 10.0f }, { -4.2f, 7.8f, -2.0f }, { -4.4f, 8.2f, -14.0f },
			{ -4.4f, 8.2f, -26.0f }, { -4.4f, 8.0f, -38.0f }
		}));
		asset.chains.push_back(makeChain(1, false, {
			{ 0.0f, -7.2f, 10.0f }, { 0.0f, -7.8f, -2.0f }, { 0.0f, -8.0f, -14.0f },
			{ 0.0f, -8.0f, -26.0f }, { 0.0f, -8.0f, -38.0f }
		}));
		// 3-node short/shoulder-length side strand (node 0 crown, node 1 ear, node 2 shoulder/pauldron)
		asset.chains.push_back(makeChain(2, true, {
			{ -5.8f, 0.5f, 9.5f }, { -6.5f, 0.5f, -2.0f }, { -8.5f, 0.5f, -13.5f }
		}));

		// Bulky armor protruding far past bind hair on chest (16u), back (13u), shoulders & pauldrons (8.5u)
		const ColliderSet bulkyArmorCol = MakeBodySurfaceColliders(16.0f, 13.0f, 12.0f, 8.5f);
		Transform         headWorld{};
		SolverConfig      cfg;
		HairPhysicsInstance sim;
		sim.Initialize(asset, bulkyArmorCol, headWorld, cfg.collisionMargin);

		// Step to standing rest equilibrium
		StepTelemetry tel{};
		for (int f = 1; f <= 120; ++f) {
			tel = sim.Step(1.0f / 60.0f, headWorld, bulkyArmorCol, cfg);
		}
		Require(tel.isSleeping, "Hair over bulky armor must settle to sleep");

		std::vector<SegmentTransform> segs;
		std::vector<std::uint32_t>    offsets;
		sim.ComputeSegmentTransforms(segs, offsets);

		// Check upper-head crown/temple/ear vertices bound to Segment 0: near-zero deformation!
		const std::array<Vec3, 3> upperTestPts{
			Vec3{ -4.5f, 6.8f, 6.0f },
			Vec3{ 0.0f, -7.5f, 5.5f },
			Vec3{ -6.2f, 0.5f, 4.5f }
		};
		for (std::size_t ci = 0; ci < asset.chains.size(); ++ci) {
			const auto& nodes = sim.GetChainCurrentNodes(ci);
			const Vec3  t0Bind = (asset.chains[ci].restNodes[1] - asset.chains[ci].restNodes[0]).Normalized();
			const Vec3  t0Curr = (nodes[1] - nodes[0]).Normalized();
			const float cosTilt = std::clamp(t0Bind.Dot(t0Curr), -1.0f, 1.0f);
			Require(cosTilt > 0.9990f, "Segment 0 on upper-head chains must not tilt over bulky lower armor (< 2.5 deg)");

			const Vec3 skinnedUpper = segs[offsets[ci] + 0].TransformPoint(upperTestPts[ci]);
			const float upperDisp = (skinnedUpper - upperTestPts[ci]).Length();
			Require(upperDisp < 0.15f, "Top-of-head hair vertices must remain undeformed despite bulky armor below");
		}

		// Lower torso-zone nodes (node 2..4) must STILL clear the bulky armor cleanly
		for (std::size_t ci = 0; ci < 2; ++ci) {
			const auto& nodes = sim.GetChainCurrentNodes(ci);
			for (std::size_t j = 2; j < nodes.size(); ++j) {
				float sd = 0.0f;
				Vec3  nrm{};
				Require(EvalTorsoSurfaceSignedDist(nodes[j], bulkyArmorCol, sd, nrm), "Lower node in torso band");
				Require(sd >= 0.35f, "Lower nodes must still cleanly clear bulky armor");
			}
		}
	}

	void Test_Physics_StandingStillSlopedBackZeroClipping()
	{
		// Reproduces standing-still back clipping on a steeply sloped upper-back / shoulder-blade / lumbar armor profile.
		// Horizontal radial projection must clear every sloped Z row cleanly in 1 pass with zero residual penetration
		// and zero upward Z-bunching.
		ColliderSet slopedBackCol{};
		slopedBackCol.head = { true, { 0.0f, 2.47f, 5.18f }, { 6.31f, 7.51f, 6.17f } };
		slopedBackCol.torsoValid = true;
		slopedBackCol.torsoOrigin = { 0.0f, -1.2f, -7.3f };
		slopedBackCol.torsoRight = { 1.0f, 0.0f, 0.0f };
		slopedBackCol.torsoFwd = { 0.0f, 1.0f, 0.0f };
		slopedBackCol.torsoUp = { 0.0f, 0.0f, 1.0f };

		auto& g = slopedBackCol.torsoSurface;
		g.valid = true;
		g.activeZMin = -46.0f;
		g.activeZMax = 0.0f;
		g.centerX.fill(0.0f);
		g.centerY.fill(0.0f);
		float maxR = 0.0f;
		constexpr float kTwoPi = 6.28318530717958647692f;
		for (std::size_t r = 0; r < TorsoSurfaceGrid::kZRows; ++r) {
			const float zt = TorsoSurfaceGrid::kZMin + static_cast<float>(r) * TorsoSurfaceGrid::kZStep;
			// Steep upper-back slope (4u at neck z=0 -> 11.5u at shoulder blade z=-8 -> 9.0u waist -> 13.0u lower armor/hip)
			float rBack = 9.0f;
			if (zt > -8.0f) {
				const float t = std::clamp(-zt / 8.0f, 0.0f, 1.0f);
				rBack = 4.0f + 7.5f * t;
			} else if (zt > -24.0f) {
				const float t = std::clamp((-zt - 8.0f) / 16.0f, 0.0f, 1.0f);
				rBack = 11.5f - 2.5f * t;
			} else {
				const float t = std::clamp((-zt - 24.0f) / 20.0f, 0.0f, 1.0f);
				rBack = 9.0f + 4.0f * t;
			}
			const float rFront = 11.0f;
			const float rSide = 10.5f;
			for (std::size_t c = 0; c < TorsoSurfaceGrid::kThetaCols; ++c) {
				const float theta = -kPi + static_cast<float>(c) * (kTwoPi / static_cast<float>(TorsoSurfaceGrid::kThetaCols));
				const float ct = std::cos(theta);
				const float st = std::sin(theta);
				const float ry = (st >= 0.0f) ? rFront : rBack;
				const float val = (rSide * ry) / std::hypot(ry * ct, rSide * st);
				g.radii[r * TorsoSurfaceGrid::kThetaCols + c] = val;
				maxR = (std::max)(maxR, val);
			}
		}
		g.maxRadius = maxR;

		// Direct 1-pass vertex projection check right on the steep shoulder-blade slope (z_t = -6, rBack = 9.625)
		// and deep penetration on mid-back / lower-back
		const std::array<Vec3, 3> penetratingBackVerts{
			Vec3{ -2.0f, -7.5f, -13.3f },   // z_t = -6.0 (steep shoulder blade slope)
			Vec3{  2.5f, -8.5f, -15.3f },   // z_t = -8.0 (peak shoulder blade armor)
			Vec3{ -1.5f, -8.0f, -43.3f }    // z_t = -36.0 (sloped lower back / hip)
		};
		for (const auto& origPt : penetratingBackVerts) {
			Vec3 p = origPt;
			const bool hit = ProjectPointOutsideTorsoSurfaceDirectional(p, slopedBackCol, 0.45f, -1, true);
			Require(hit, "Penetrating back vertex must trigger torso surface projection");
			Require(std::abs(p.z - origPt.z) < 0.01f, "Horizontal radial projection must not cause Z-sliding/bunching");
			// Verify zero residual penetration after 1 single pass (radial clearance >= 0.44)
			const Vec3  rel = p - slopedBackCol.torsoOrigin;
			const float rAfter = std::hypot(rel.x, rel.y);
			float       sdAfter = 0.0f;
			Vec3        nrmAfter{};
			Require(EvalTorsoSurfaceSignedDist(p, slopedBackCol, sdAfter, nrmAfter), "Projected pt in torso band");
			Require(sdAfter >= 0.30f && p.y < origPt.y - 1.5f && rAfter > 9.0f,
				"Single pass on sloped back must leave zero residual penetration");
		}

		// Full chain standing still until sleep over sloped back
		AnalyzedHairAsset asset;
		asset.cacheKey = 117;
		asset.regime = HairRegime::kLongRegion;
		GuideChain backChain;
		backChain.id = 0;
		backChain.restNodes = {
			{ 0.0f, -7.0f, 10.0f }, { 0.0f, -7.5f, -2.0f }, { 0.0f, -8.0f, -15.3f },
			{ 0.0f, -8.0f, -27.3f }, { 0.0f, -8.0f, -39.3f }
		};
		for (std::size_t i = 0; i + 1 < backChain.restNodes.size(); ++i) {
			backChain.segmentLengths.push_back((backChain.restNodes[i + 1] - backChain.restNodes[i]).Length());
		}
		backChain.nodeStiffness.assign(5, 0.75f);
		backChain.nodeRadius.assign(5, 0.85f);
		asset.chains.push_back(backChain);

		Transform           headWorld{};
		SolverConfig        cfg;
		HairPhysicsInstance sim;
		sim.Initialize(asset, slopedBackCol, headWorld, cfg.collisionMargin);

		StepTelemetry tel{};
		for (int f = 1; f <= 120; ++f) {
			tel = sim.Step(1.0f / 60.0f, headWorld, slopedBackCol, cfg);
		}
		Require(tel.isSleeping, "Standing-still back chain must settle into sleep cleanly");

		const auto& nodes = sim.GetChainCurrentNodes(0);
		for (std::size_t j = 2; j < nodes.size(); ++j) {
			float sd = 0.0f;
			Vec3  nrm{};
			Require(EvalTorsoSurfaceSignedDist(nodes[j], slopedBackCol, sd, nrm), "Back node inside torso band");
			Require(sd >= 0.30f, "Standing-still back hair nodes must have zero clipping on sloped back");
		}
	}

	void Test_Physics_CenteredTorsoWalkingLeanBackNoClipping()
	{
		// Reproduces real Skyrim female skeleton geometry from logs where Spine2 sits only ~2.2u from back skin
		// and ~16.3u behind bust. With spineFwdOffset centering each torso slice at the geometric front/back midpoint,
		// wide back hair vertices (x = -6..+6) must project straight backward with zero clipping even under forward walk lean.
		auto makeCenteredRealTorso = [](float a_spineLeanBackY) -> ColliderSet {
			ColliderSet col{};
			col.head = { true, { 0.0f, 2.47f, 5.18f }, { 6.31f, 7.51f, 6.17f } };
			col.torsoValid = true;
			col.torsoOrigin = { 0.0f, -1.2f, -7.3f };
			const Vec3 spine2{ 0.0f, -1.2f + a_spineLeanBackY, -29.3f };
			col.torsoUp = (col.torsoOrigin - spine2).Normalized();
			col.torsoRight = { 1.0f, 0.0f, 0.0f };
			col.torsoFwd = col.torsoUp.Cross(col.torsoRight).Normalized();

			auto& g = col.torsoSurface;
			g.valid = true;
			g.activeZMin = -46.0f;
			g.activeZMax = 0.0f;
			g.centerX.fill(0.0f);
			float           maxR = 0.0f;
			constexpr float kTwoPi = 6.28318530717958647692f;
			for (std::size_t r = 0; r < TorsoSurfaceGrid::kZRows; ++r) {
				const float zt = TorsoSurfaceGrid::kZMin + static_cast<float>(r) * TorsoSurfaceGrid::kZStep;
				// Spine sits ~2.2u from back skin and ~15.2u from front chest -> midpoint fwdOffset = +6.5u
				const float neckBlend = std::clamp((-zt - 1.0f) / 5.0f, 0.0f, 1.0f);
				const float fwdOff = 6.5f * neckBlend;
				g.spineFwdOffset[r] = fwdOff;
				g.centerY[r] = fwdOff;
				const float rx = (zt > -4.0f) ? (4.0f + 5.0f * std::clamp(-zt / 4.0f, 0.0f, 1.0f)) : 9.5f;
				const float ry = (zt > -4.0f) ? (3.8f + 4.9f * std::clamp(-zt / 4.0f, 0.0f, 1.0f)) : 8.7f;
				for (std::size_t c = 0; c < TorsoSurfaceGrid::kThetaCols; ++c) {
					const float theta = -kPi + static_cast<float>(c) * (kTwoPi / static_cast<float>(TorsoSurfaceGrid::kThetaCols));
					const float val = (rx * ry) / std::hypot(ry * std::cos(theta), rx * std::sin(theta));
					g.radii[r * TorsoSurfaceGrid::kThetaCols + c] = val;
					maxR = (std::max)(maxR, val);
				}
			}
			g.maxRadius = maxR;
			return col;
		};

		const ColliderSet leanCol = makeCenteredRealTorso(-6.5f);  // matches walking forward lean in log 02:10:06
		// Wide back hair vertices spanning left shoulder blade, spine groove, and right shoulder blade
		for (float x : { -6.0f, -3.0f, 0.0f, 3.0f, 6.0f }) {
			Vec3       p{ x, -5.0f, -22.0f };
			const Vec3 orig = p;
			Require(ProjectPointOutsideTorsoSurfaceDirectional(p, leanCol, 0.45f, -1, true),
				"Walking-lean back vertex must project outside centered back surface");
			float sdAfter = 0.0f;
			Vec3  nrmAfter{};
			Require(EvalTorsoSurfaceSignedDist(p, leanCol, sdAfter, nrmAfter), "Projected back vert inside torso Z band");
			Require(sdAfter >= 0.42f && p.y < orig.y - 0.60f,
				"Centered torso grid must push wide back hair cleanly backward with zero residual clipping");
			Require(std::abs(p.x - orig.x) < 1.2f,
				"Centered torso grid must push backward rather than shearing hair sideways");
		}
	}

	void Test_RestFrame_BindLeanMappingAndPlausibility()
	{
		namespace RF = DynamicHairPhysics::RestFrame;

		// Canonical fallback reproduces the vanilla reference pose seen in head space
		const RF::BindHeadFrame canon = RF::CanonicalBindHeadFrame(RF::kCanonicalBindNeck.Length());
		Require(!canon.fromSkin, "Canonical frame must report it is not skin-derived");
		Require((RF::TorsoLocalToHead(canon, {}) - Vec3{ 0.0f, -1.4f, -7.3f }).Length() < 0.02f,
			"Canonical frame must hang the Neck at (0,-1.4,-7.3)");
		const Vec3 spine2 = RF::TorsoLocalToHead(canon, { 0.0f, 0.0f, -std::hypot(3.0f, 21.8f) });
		Require((spine2 - Vec3{ 0.0f, -4.4f, -29.1f }).Length() < 0.05f,
			"Canonical frame must hang Spine2 at (0,-4.4,-29.1) like the vanilla reference pose");
		Require(std::abs(RF::TorsoLeanDeg(canon) - 7.84f) < 0.1f, "Canonical torso lean must be ~7.8 deg");

		// Skin-derived frame inverts the bind head->torso transform exactly, even when the torso origin is not the Neck
		const float lean = 0.17f;
		const Vec3  neckInTorso{ 0.0f, 0.6f, -0.4f };
		Transform   headToTorso;
		headToTorso.rot = RotX(lean);
		headToTorso.pos = neckInTorso + Vec3{ 0.0f, 1.2f, 7.3f };
		const RF::BindHeadFrame skin = RF::SkinBindHeadFrame(headToTorso, neckInTorso);
		Require(skin.fromSkin, "Skin frame must report it is skin-derived");
		Require(RF::TorsoLocalToHead(skin, headToTorso.pos - neckInTorso).Length() < 1e-3f,
			"Head bone origin must map back to the head-space origin");
		const Vec3 neckHead = RF::TorsoLocalToHead(skin, {});
		Require((headToTorso.ApplyPoint(neckHead) - neckInTorso).Length() < 1e-3f,
			"Neck must round-trip through the bind head frame");
		Require(std::abs(RF::TorsoLeanDeg(skin) - lean * 57.29578f) < 0.05f,
			"Head tilted back in torso space must read as the torso leaning toward the face");

		Require(RF::IsPlausibleBindHead(headToTorso, neckInTorso), "A humanoid bind head must be accepted");
		Transform below = headToTorso;
		below.pos = neckInTorso + Vec3{ 0.0f, 1.0f, -6.0f };
		Require(!RF::IsPlausibleBindHead(below, neckInTorso), "Head below the neck must be rejected");
		Transform farAway = headToTorso;
		farAway.pos = neckInTorso + Vec3{ 0.0f, 0.0f, 30.0f };
		Require(!RF::IsPlausibleBindHead(farAway, neckInTorso), "Head 30u above the neck must be rejected");
		Transform pitched = headToTorso;
		pitched.rot = RotX(kPi * 0.5f);
		Require(!RF::IsPlausibleBindHead(pitched, neckInTorso), "Head pitched 90 deg must be rejected");
		Transform backwards = headToTorso;
		backwards.rot = RotZ(kPi);
		Require(!RF::IsPlausibleBindHead(backwards, neckInTorso), "Head facing away from the torso must be rejected");
		Transform leanedBack = headToTorso;
		leanedBack.rot = RotX(-0.11f);
		Require(!RF::IsPlausibleBindHead(leanedBack, neckInTorso),
			"A torso leaning away from the face under the head (-6.3 deg) must be rejected");
	}

	void Test_RestFrame_HeadFromPartMeshUsesPositionsNotAnchorRotation()
	{
		namespace RF = DynamicHairPhysics::RestFrame;

		// Model space shared by the body and the face mesh; the Head bone's own axes are not model-aligned.
		Transform headBind;  // Head bone -> model
		headBind.rot = RotZ(0.30f).MulMat(RotX(0.10f));
		headBind.pos = { 1.5f, -2.0f, 120.0f };
		const Vec3 neckModel = headBind.ApplyPoint({ 0.0f, -1.4f, -7.3f });
		const Vec3 spine2Model = headBind.ApplyPoint({ 0.0f, -4.4f, -29.1f });

		// Body reference torso space built from positions, like BuildBodySurfaceProfile does
		const Vec3 up = (neckModel - spine2Model).Normalized();
		Vec3       right = headBind.rot.MulVec({ 1.0f, 0.0f, 0.0f });
		right = (right - up * right.Dot(up)).Normalized();
		const Vec3 fwd = up.Cross(right).Normalized();
		Transform  refSkinToTorso;
		refSkinToTorso.rot = Mat3::FromColumns(right, fwd, up).Transpose();
		refSkinToTorso.pos = refSkinToTorso.rot.MulVec(-neckModel);

		// Body and face mesh agree on where Spine2 is, but the face mesh's Spine2 bone is rotated 14 degrees.
		Transform s2BodyBind;
		s2BodyBind.rot = RotX(0.05f);
		s2BodyBind.pos = spine2Model;
		Transform s2FaceBind = s2BodyBind;
		s2FaceBind.rot = RotX(0.05f + 0.2443f);

		const Vec3      spine2InTorso = refSkinToTorso.ApplyPoint(spine2Model);
		const Vec3      neckInTorso = refSkinToTorso.ApplyPoint(neckModel);
		const Transform headToTorso = RF::HeadToTorsoFromPositions(
			refSkinToTorso.rot, spine2InTorso, headBind.Inverse(), s2FaceBind.Inverse());

		const RF::BindHeadFrame frame = RF::SkinBindHeadFrame(headToTorso, neckInTorso);
		Require((RF::TorsoLocalToHead(frame, {}) - Vec3{ 0.0f, -1.4f, -7.3f }).Length() < 0.02f,
			"Positions-only alignment must hang the Neck at (0,-1.4,-7.3) despite the rotated anchor bone");
		Require(std::abs(RF::TorsoLeanDeg(frame) - 7.84f) < 0.1f, "Positions-only alignment must keep the ~7.8 deg bind lean");
		Require(RF::IsPlausibleBindHead(headToTorso, neckInTorso), "The aligned bind head must be accepted");

		// The old chain through the anchor's rotation swings the head around Spine2 and lands far off.
		const Transform chained = refSkinToTorso.Compose(s2BodyBind).Compose(s2FaceBind.Inverse()).Compose(headBind);
		const RF::BindHeadFrame chainedFrame = RF::SkinBindHeadFrame(chained, neckInTorso);
		Require((RF::TorsoLocalToHead(chainedFrame, {}) - Vec3{ 0.0f, -1.4f, -7.3f }).Length() > 4.0f,
			"Sanity: chaining through the anchor rotation must visibly misplace the Neck");
	}

	void Test_RestFrame_ReconstructBindNeckFromSpine2()
	{
		namespace RF = DynamicHairPhysics::RestFrame;

		// Matches CBBE/vanilla femalebody_1.nif bind geometry (missing NPC Neck [Neck]):
		// Spine2->Spine1 leans ~6.2 deg backward while true Neck->Spine2 leans ~7.7 deg forward (~14 deg error).
		const Vec3 spine1Bind{ 0.0f, -4.77f, 80.22f };
		const Vec3 spine2Bind{ 0.0f, -5.94f, 91.02f };
		const Vec3 trueNeckBind{ 0.0f, -2.96f, 113.09f };

		Transform spine2BoneToSkin;
		spine2BoneToSkin.rot = RotZ(0.18f).MulMat(RotX(-0.11f)).MulMat(RotY(0.07f));
		spine2BoneToSkin.pos = spine2Bind;
		const Transform spine2SkinToBone = spine2BoneToSkin.Inverse();

		// Local Neck offset in Spine2 bone space is invariant under arbitrary live animation of Spine2.
		const Vec3 neckLocalInSpine2 = spine2SkinToBone.ApplyPoint(trueNeckBind);
		Transform  liveSpine2World;
		liveSpine2World.rot = RotZ(1.15f).MulMat(RotX(0.35f)).MulMat(RotY(-0.22f));
		liveSpine2World.pos = { 420.0f, -180.0f, 95.0f };
		const Vec3 liveNeckWorldPos = liveSpine2World.ApplyPoint(neckLocalInSpine2);
		const Vec3 liveNeckInSpine2 = liveSpine2World.Inverse().ApplyPoint(liveNeckWorldPos);

		Vec3 predNeck{};
		Require(
			RF::ReconstructBindNeckFromSpine2(spine2SkinToBone, liveNeckInSpine2, spine1Bind, true, predNeck),
			"ReconstructBindNeckFromSpine2 must succeed on a valid humanoid Spine2->Neck offset");
		Require(
			(predNeck - trueNeckBind).Length() < 1e-4f,
			"Reconstructed bind Neck must match true bind Neck regardless of live Spine2 pose");

		const Vec3  reconstructedUp = (predNeck - spine2Bind).Normalized();
		const float reconstructedLeanDeg = std::atan2(reconstructedUp.y, reconstructedUp.z) * 57.29578f;
		const Vec3  fallbackUp = (spine2Bind - spine1Bind).Normalized();
		const float fallbackLeanDeg = std::atan2(fallbackUp.y, fallbackUp.z) * 57.29578f;
		Require(reconstructedLeanDeg > 7.0f && reconstructedLeanDeg < 8.5f,
			"Reconstructed bind torso up must lean ~7.7 deg forward like live Neck-Spine2");
		Require(reconstructedLeanDeg - fallbackLeanDeg > 13.0f,
			"Sanity: fallback Spine2-Spine1 must differ by >13 deg from true Neck-Spine2");

		// Reject implausible offsets (too short, too long, inverted downward, or NaN)
		Vec3       bad{};
		const Vec3 shortLocal = spine2SkinToBone.ApplyPoint(spine2Bind + Vec3{ 0.0f, 0.0f, 5.0f });
		Require(!RF::ReconstructBindNeckFromSpine2(spine2SkinToBone, shortLocal, spine1Bind, true, bad),
			"Too-short Spine2->Neck (<10u) must be rejected");
		const Vec3 longLocal = spine2SkinToBone.ApplyPoint(spine2Bind + Vec3{ 0.0f, 0.0f, 45.0f });
		Require(!RF::ReconstructBindNeckFromSpine2(spine2SkinToBone, longLocal, spine1Bind, true, bad),
			"Too-long Spine2->Neck (>38u) must be rejected");
		const Vec3 invertedLocal = spine2SkinToBone.ApplyPoint(spine2Bind + Vec3{ 0.0f, 0.0f, -20.0f });
		Require(!RF::ReconstructBindNeckFromSpine2(spine2SkinToBone, invertedLocal, spine1Bind, true, bad),
			"Inverted Spine2->Neck opposite Spine1->Spine2 must be rejected");
		Require(!RF::ReconstructBindNeckFromSpine2(spine2SkinToBone, { std::numeric_limits<float>::quiet_NaN(), 0.0f, 0.0f }, spine1Bind, true, bad),
			"Non-finite Spine2->Neck offset must be rejected");
	}

	void Test_Physics_CollarLiftOnlyForBackHairOverArmorCollars()
	{
		namespace P = DynamicHairPhysics::Physics;
		P::TorsoSurfaceGrid bare;
		bare.valid = true;
		bare.activeZMax = 0.0f;
		P::TorsoSurfaceGrid collar = bare;
		collar.activeZMax = 2.0f;
		P::TorsoSurfaceGrid tall = bare;
		tall.activeZMax = 4.0f;

		Require(P::CollarMaskLift(bare, -1) == 0.0f, "A bare neck must not lift the body zone");
		Require(std::abs(P::CollarMaskLift(collar, -1) - 2.0f) < 1e-5f, "Back hair must follow a collar rim at z_t=2");
		Require(std::abs(P::CollarMaskLift(tall, -1) - 4.0f) < 1e-5f, "A collar reaching the grid top must lift the zone all the way");
		P::TorsoSurfaceGrid beyond = bare;
		beyond.activeZMax = 9.0f;
		Require(std::abs(P::CollarMaskLift(beyond, -1) - P::TorsoSurfaceGrid::kZMax) < 1e-5f,
			"The collar lift must stay capped at the grid top");
		Require(P::CollarMaskLift(collar, 0) == 0.0f && P::CollarMaskLift(collar, 1) == 0.0f,
			"Front and undecided hair must keep the bare-neck fade");
		P::TorsoSurfaceGrid invalid = collar;
		invalid.valid = false;
		Require(P::CollarMaskLift(invalid, -1) == 0.0f, "No grid, no lift");
	}

	void Test_Physics_BackHairExtraMarginOnlyBehindAndSmooth()
	{
		namespace P = DynamicHairPhysics::Physics;
		Require(P::BackHairExtraMargin(1.0f) == 0.0f && P::BackHairExtraMargin(0.0f) == 0.0f,
			"Front and side hair must keep the plain torso margin");
		Require(std::abs(P::BackHairExtraMargin(-1.0f) - 0.25f) < 1e-6f, "Back hair gets the full extra clearance");
		Require(std::abs(P::BackHairExtraMargin(-0.5f) - 0.125f) < 1e-6f, "The extra clearance ramps with the side strength");
		Require(std::abs(P::BackHairExtraMargin(-0.36f) - P::BackHairExtraMargin(-0.34f)) < 0.01f,
			"No seam where the back side hint switches on (-0.35)");
		Require(std::abs(P::BackHairExtraMargin(-1.0f, 0.5f) - 0.75f) < 1e-6f, "Walking adds its motion to back hair");
		Require(std::abs(P::BackHairExtraMargin(-1.0f, 5.0f) - 1.05f) < 1e-6f, "Walking clearance is capped at 0.8");
		Require(P::BackHairExtraMargin(1.0f, 0.5f) == 0.0f, "Walking never pushes front hair");
	}

	void Test_Physics_TorsoBackMotionOnlyWhileTheBodyMoves()
	{
		namespace P = DynamicHairPhysics::Physics;
		P::TorsoFrame still;
		still.valid = true;
		still.origin = { 0.0f, -1.4f, -7.3f };
		Require(P::TorsoBackMotion(still, still) == 0.0f, "Standing still adds no clearance");
		Require(P::TorsoBackMotion(P::TorsoFrame{}, still) == 0.0f, "No previous frame, no motion");

		P::TorsoFrame stepped = still;
		stepped.origin = still.origin + Vec3{ 0.0f, 0.4f, 0.0f };
		Require(std::abs(P::TorsoBackMotion(still, stepped) - 0.4f) < 1e-4f, "A torso shift under the head reads as motion");

		// The torso pitches 1 degree about the Neck: the lower back swings furthest (42 units down, 10 back).
		const float a = 1.0f * 0.01745329f;
		P::TorsoFrame pitched = still;
		pitched.fwd = { 0.0f, std::cos(a), std::sin(a) };
		pitched.up = { 0.0f, -std::sin(a), std::cos(a) };
		const float expected = a * std::sqrt(42.0f * 42.0f + 10.0f * 10.0f);
		Require(std::abs(P::TorsoBackMotion(still, pitched) - expected) < 0.01f, "A torso pitch is measured at the lower back");

		P::TorsoFrame teleported = still;
		teleported.origin = still.origin + Vec3{ 0.0f, 0.0f, 50.0f };
		Require(P::TorsoBackMotion(still, teleported) == 0.0f, "A teleport is not walking");
	}

	void Test_Physics_RestDrapeInBindFrameNoFrontFloatOrBackClip()
	{
		// Live/bind torso leans ~7.8 deg toward the face (Spine2 3u behind the Neck); the old upright rest frame did not.
		const ColliderSet leanCol = MakeBodySurfaceColliders(12.0f, 12.5f, 11.0f, 6.0f, -3.0f);
		const ColliderSet uprightCol = MakeBodySurfaceColliders(12.0f, 12.5f, 11.0f, 6.0f, 0.0f);
		Require(std::abs(std::atan2(leanCol.torsoUp.y, leanCol.torsoUp.z) * 57.29578f - 7.8f) < 0.3f,
			"Test torso must lean like Skyrim's bind pose");

		auto surfacePoint = [&](float a_zt, float a_fwd, float a_x) {
			return leanCol.torsoOrigin + leanCol.torsoRight * a_x + leanCol.torsoFwd * a_fwd + leanCol.torsoUp * a_zt;
		};
		auto chestR = [](float a_zt) {
			return 12.0f * (0.82f + 0.18f * std::exp(-((a_zt + 14.0f) * (a_zt + 14.0f)) / 72.0f));
		};

		// Authored hair resting 1.2u in front of the leaning chest and 1.0u behind the leaning backplate
		AnalyzedHairAsset asset;
		asset.cacheKey = 131;
		asset.regime = HairRegime::kLongRegion;
		auto makeChain = [](std::uint16_t a_id, const std::vector<Vec3>& a_nodes) {
			GuideChain c;
			c.id = a_id;
			c.restNodes = a_nodes;
			for (std::size_t i = 0; i + 1 < c.restNodes.size(); ++i) {
				c.segmentLengths.push_back((c.restNodes[i + 1] - c.restNodes[i]).Length());
			}
			c.nodeStiffness.assign(c.restNodes.size(), 0.75f);
			c.nodeRadius.assign(c.restNodes.size(), 0.8f);
			return c;
		};
		asset.chains.push_back(makeChain(0, {
			{ 0.0f, 6.5f, 4.0f }, { 0.0f, 9.0f, -3.0f },
			surfacePoint(-10.0f, chestR(-10.0f) + 1.2f, 0.0f),
			surfacePoint(-16.0f, chestR(-16.0f) + 1.2f, 0.0f),
			surfacePoint(-22.0f, chestR(-22.0f) + 1.2f, 0.0f)
		}));
		asset.chains.push_back(makeChain(1, {
			{ 0.0f, -7.2f, 4.0f }, { 0.0f, -9.0f, -4.0f },
			surfacePoint(-10.0f, -13.5f, 0.0f),
			surfacePoint(-16.0f, -13.5f, 0.0f),
			surfacePoint(-22.0f, -13.5f, 0.0f)
		}));

		for (std::size_t ci = 0; ci < asset.chains.size(); ++ci) {
			for (std::size_t j = 2; j < asset.chains[ci].restNodes.size(); ++j) {
				float sd = 0.0f;
				Vec3  nrm{};
				Require(EvalTorsoSurfaceSignedDist(asset.chains[ci].restNodes[j], leanCol, sd, nrm) && sd > 0.75f,
					"Authored hair must start clear of the leaning body");
			}
		}

		Transform    headWorld{};
		SolverConfig cfg;

		// Sanity: an upright rest frame shoves the front hair forward off the real chest (the reported float)
		HairPhysicsInstance upright;
		upright.Initialize(asset, uprightCol, headWorld, cfg.collisionMargin);
		const float uprightPush = (upright.GetChainActiveRestNodes(0).back() - asset.chains[0].restNodes.back()).Length();
		Require(uprightPush > 1.5f, "Upright rest frame must visibly push front hair off a leaning chest (test sanity)");

		HairPhysicsInstance sim;
		sim.Initialize(asset, leanCol, headWorld, cfg.collisionMargin);
		for (std::size_t j = 2; j < asset.chains[0].restNodes.size(); ++j) {
			const float push = (sim.GetChainActiveRestNodes(0)[j] - asset.chains[0].restNodes[j]).Length();
			Require(push < 0.25f, "Bind-frame rest drape must leave front hair where it was authored (no float)");
		}

		// Standing still with the live torso matching the rest frame
		for (int f = 0; f < 240; ++f) {
			(void)sim.Step(1.0f / 60.0f, headWorld, leanCol, cfg);
		}
		for (std::size_t j = 2; j < asset.chains[0].restNodes.size(); ++j) {
			const float drift = (sim.GetChainCurrentNodes(0)[j] - asset.chains[0].restNodes[j]).Length();
			Require(drift < 0.6f, "Front hair must hang where it was authored while standing still");
		}
		for (std::size_t j = 2; j < asset.chains[1].restNodes.size(); ++j) {
			float sd = 0.0f;
			Vec3  nrm{};
			Require(EvalTorsoSurfaceSignedDist(sim.GetChainCurrentNodes(1)[j], leanCol, sd, nrm) && sd >= 0.3f,
				"Back hair must stay outside the leaning backplate while standing still");
		}
	}

	void Test_Physics_SmoothCapsuleProjectionNoCliffOrSideStep()
	{
		// Pauldron dome similar to Bloodborne armor (R = 7.0)
		const CapsuleCollider pauld{ true, { 12.0f, -4.0f, -13.4f }, { 12.0f, -4.0f, -12.6f }, 7.0f, true };
		const Vec3            torsoOrigin{ 0.0f, -1.4f, -7.3f };
		const Vec3            torsoFwd{ 0.0f, 1.0f, 0.0f };
		const Vec3            torsoRight{ 1.0f, 0.0f, 0.0f };

		// 1. Sweep across the old wrongComp == 0.60 boundary on a back strand (sideStrength = -1.0)
		Vec3 prevOut{};
		for (int i = 0; i <= 20; ++i) {
			const float ang = 0.35f + 0.05f * static_cast<float>(i); // sin(ang) sweeps across 0.60
			const float r = 6.2f;                                     // 0.8u inside pauldron
			Vec3        pt{ 12.0f + r * std::cos(ang), -4.0f + r * std::sin(ang), -13.0f };
			const bool  hit = ProjectPointOutsideCapsuleSmooth(pt, pauld, 0.25f, -1.0f, true, torsoFwd, torsoRight, torsoOrigin);
			Require(hit, "Point inside pauldron must be projected out");

			float sdAfter = 0.0f;
			Vec3  nAfter{};
			EvalCapsuleSignedDist(pt, pauld, sdAfter, nAfter);
			Require(sdAfter >= 0.24f, "Smooth capsule projection must guarantee full clearance");

			if (i > 0) {
				const float jump = (pt - prevOut).Length();
				Require(jump < 1.2f, "Smooth capsule projection must have no cliff jump across wrongComp == 0.60");
			}
			prevOut = pt;
		}

		// 2. Sweep sideStrength continuously across the old +/-0.35 step
		Vec3 prevSide{};
		for (int i = 0; i <= 10; ++i) {
			const float s = 0.20f + 0.03f * static_cast<float>(i); // 0.20 .. 0.50 across 0.35
			Vec3        pt{ 16.5f, -8.0f, -13.0f };
			const bool  hit = ProjectPointOutsideCapsuleSmooth(pt, pauld, 0.25f, s, true, torsoFwd, torsoRight, torsoOrigin);
			Require(hit, "Point inside pauldron must be projected out");
			if (i > 0) {
				const float jump = (pt - prevSide).Length();
				Require(jump < 0.25f, "Smooth capsule projection must vary continuously across sideStrength == 0.35");
			}
			prevSide = pt;
		}
	}

	void Test_Physics_CollisionEdgeRelaxationEliminatesShoulderRip()
	{
		// Build a 10x3 vertical hair card passing straight through a spherical pauldron (R = 6.6),
		// straddling both its horizontal center and vertical equator (reproducing the Line 1254 pauldron rip).
		const CapsuleCollider pauld{ true, { 7.5f, -12.2f, -12.8f }, { 7.5f, -12.2f, -12.0f }, 6.6f, true };
		const Vec3            torsoOrigin{ 0.6f, -0.7f, -7.3f };
		const Vec3            torsoFwd = Vec3{ 0.88f, 0.48f, 0.0f }.Normalized();
		const Vec3            torsoRight = Vec3{ 0.48f, -0.88f, 0.0f }.Normalized();
		const Vec3            torsoUp{ 0.0f, 0.0f, 1.0f };

		constexpr int           kRows = 12;
		constexpr int           kCols = 3;
		std::vector<Vec3>       rest;
		std::vector<float>      mob;
		std::vector<float>      sstr;
		std::vector<MeshEdge>   edges;
		rest.reserve(kRows * kCols);
		for (int r = 0; r < kRows; ++r) {
			for (int c = 0; c < kCols; ++c) {
				const float x = 6.9f + static_cast<float>(c) * 0.6f;
				const float y = -11.9f - static_cast<float>(c) * 0.2f;
				const float z = -4.0f - static_cast<float>(r) * 1.4f;
				rest.push_back({ x, y, z });
				// Top row acts as locked scalp/DHH-pinned anchor (mobility = 0)
				mob.push_back((r == 0) ? 0.0f : 1.0f);
				sstr.push_back(-1.0f);
			}
		}
		auto vid = [&](int r, int c) -> std::uint32_t { return static_cast<std::uint32_t>(r * kCols + c); };
		auto addE = [&](std::uint32_t u, std::uint32_t v) {
			edges.push_back({ u, v, (rest[v] - rest[u]).Length() });
		};
		for (int r = 0; r < kRows; ++r) {
			for (int c = 0; c < kCols; ++c) {
				if (c + 1 < kCols) addE(vid(r, c), vid(r, c + 1));
				if (r + 1 < kRows) addE(vid(r, c), vid(r + 1, c));
				if (r + 1 < kRows && c + 1 < kCols) addE(vid(r, c), vid(r + 1, c + 1));
			}
		}

		std::vector<Vec3>         pos = rest;
		std::vector<std::uint8_t> collided(rest.size(), 0);
		for (std::size_t i = 0; i < pos.size(); ++i) {
			if (mob[i] <= 0.0f) continue;
			if (ProjectPointOutsideCapsuleSmooth(pos[i], pauld, 0.25f, sstr[i], true, torsoFwd, torsoRight, torsoOrigin)) {
				collided[i] = 1;
			}
		}

		auto maxRatio = [&](const std::vector<Vec3>& a_p) {
			float mr = 1.0f;
			for (const auto& e : edges) {
				mr = (std::max)(mr, (a_p[e.v] - a_p[e.u]).Length() / e.restLen);
			}
			return mr;
		};
		const float beforeRatio = maxRatio(pos);
		Require(beforeRatio > 2.5f, "Test setup must reproduce an antipodal pauldron stretch before relaxation");

		struct Ctx
		{
			CapsuleCollider cap;
			Vec3            fwd, right, orig;
			const std::vector<float>* sstr;
		} ctx{ pauld, torsoFwd, torsoRight, torsoOrigin, &sstr };

		auto reproj = [](void* a_raw, std::uint32_t a_v, Vec3& a_ioP) {
			const auto* c = static_cast<const Ctx*>(a_raw);
			(void)ProjectPointOutsideCapsuleSmooth(a_ioP, c->cap, 0.25f, (*c->sstr)[a_v], true, c->fwd, c->right, c->orig);
		};

		EdgeRelaxScratch scratch;
		const bool       relaxed = RelaxCollisionEdgeStretch(
			pos, rest, mob, sstr, edges, collided, torsoOrigin, torsoFwd, torsoRight, torsoUp, reproj, &ctx, scratch, 6);
		Require(relaxed, "Edge relaxation must run when shoulder edges are over-stretched");

		const float afterRatio = maxRatio(pos);
		float       afterMaxDiff = 0.0f;
		for (const auto& e : edges) {
			afterMaxDiff = (std::max)(afterMaxDiff, (pos[e.v] - pos[e.u]).Length() - e.restLen);
		}
		Require(afterRatio < beforeRatio * 0.25f && afterMaxDiff < 3.0f,
			"Edge relaxation must collapse dead-center 20x antipodal pauldron stretch cleanly");

		// Locked top-row anchors must never move
		for (int c = 0; c < kCols; ++c) {
			const float anchorMove = (pos[vid(0, c)] - rest[vid(0, c)]).Length();
			Require(anchorMove < 1e-6f, "Zero-mobility anchor vertices must never move during edge relaxation");
		}
		// Zero residual clipping inside the pauldron
		for (std::size_t i = 0; i < pos.size(); ++i) {
			if (mob[i] <= 0.0f) continue;
			float sd = 0.0f;
			Vec3  n{};
			EvalCapsuleSignedDist(pos[i], pauld, sd, n);
			Require(sd >= 0.20f, "Relaxed vertices must remain cleanly outside the pauldron collider");
		}
	}

	// Dense long hair (two card layers, about 26k vertices, the size of a dense long hairstyle) hanging from the nape
	// down a bare back and over the shoulders, nodding and twisting into the body. Each frame rebuilds the pushed
	// pose the way MeshUpdater does (every vertex clamped out of the body on its own, so neighbours pushed apart
	// stretch their edges) and relaxes it with a scratch kept across frames.
	constexpr float kDrapeMargin = 0.40f;

	struct DenseDrape
	{
		ColliderSet           col;
		std::vector<Vec3>     rest;
		std::vector<float>    weight;  // body push weight, also the relax mobility (0 above the collar)
		std::vector<float>    side;
		std::vector<float>    flutterAmp;
		std::vector<float>    flutterPhase;
		std::vector<MeshEdge> edges;
	};

	// The body clamp in the shape of MeshUpdater's: the torso surface, then the fitted neck and pauldron capsules,
	// twice, each push scaled by the vertex's weight. True when it moved the point.
	bool ClampDrapeToBody(const ColliderSet& a_col, float a_weight, float a_side, float a_margin, Vec3& a_io) noexcept
	{
		if (a_weight <= 1e-3f) {
			return false;
		}
		const std::int8_t sideHint = (a_side > 0.35f) ? 1 : ((a_side < -0.35f) ? -1 : 0);
		bool              hit = false;
		for (int pass = 0; pass < 2; ++pass) {
			bool hitPass = false;
			Vec3 p = a_io;
			if (ProjectPointOutsideTorsoSurfaceDirectional(p, a_col, a_margin, sideHint, true)) {
				const Vec3 d = (p - a_io) * a_weight;
				if (d.LengthSq() > 1e-6f) {
					a_io += d;
					hitPass = true;
				}
			}
			for (const auto& cap : a_col.capsules) {
				if (!cap.valid) {
					continue;
				}
				Vec3 q = a_io;
				if (ProjectPointOutsideCapsuleSmooth(q, cap, a_margin, a_side, true, a_col.torsoFwd, a_col.torsoRight, a_col.torsoOrigin)) {
					const Vec3 d = (q - a_io) * a_weight;
					if (d.LengthSq() > 1e-6f) {
						a_io += d;
						hitPass = true;
					}
				}
			}
			if (!hitPass) {
				break;
			}
			hit = true;
		}
		return hit;
	}

	DenseDrape MakeDenseDrape()
	{
		DenseDrape d;
		d.col = MakeBodySurfaceColliders(10.0f, 7.5f, 9.0f, 4.2f);

		constexpr int kLayers = 2;
		constexpr int kCols = 110;
		constexpr int kRows = 120;
		for (int layer = 0; layer < kLayers; ++layer) {
			const auto base = static_cast<std::uint32_t>(d.rest.size());
			for (int r = 0; r < kRows; ++r) {
				const float rowT = static_cast<float>(r) / static_cast<float>(kRows - 1);
				const float z = 2.0f - 46.0f * rowT;
				for (int c = 0; c < kCols; ++c) {
					const float colT = static_cast<float>(c) / static_cast<float>(kCols - 1);
					const float phi = -kPi * (0.04f + 0.92f * colT);
					const float hang = 7.2f + 0.35f * static_cast<float>(layer);
					Vec3        p{ hang * 1.2f * std::cos(phi), -1.1f + hang * std::sin(phi), z };
					// Back -1, fading toward the sides; the body zone fades out above the collar (MeshUpdater's zone mask).
					const float side = -std::clamp(-std::sin(phi) * 1.6f, 0.0f, 1.0f);
					const float zt = (p - d.col.torsoOrigin).Dot(d.col.torsoUp);
					const float tz = std::clamp((zt - 1.0f + 1.5f) / 3.0f, 0.0f, 1.0f);
					const float w = 1.0f - tz * tz * (3.0f - 2.0f * tz);
					(void)ClampDrapeToBody(d.col, 1.0f, side, 0.6f + 0.35f * static_cast<float>(layer), p);  // draped at rest
					d.rest.push_back(p);
					d.weight.push_back(w);
					d.side.push_back(side);
					d.flutterAmp.push_back(0.6f * rowT);
					d.flutterPhase.push_back(0.09f * static_cast<float>(c) + 0.9f * static_cast<float>(layer) + 2.0f * rowT);
				}
			}
			auto vid = [&](int r, int c) { return base + static_cast<std::uint32_t>(r * kCols + c); };
			auto addE = [&](std::uint32_t u, std::uint32_t v) { d.edges.push_back({ u, v, (d.rest[v] - d.rest[u]).Length() }); };
			for (int r = 0; r < kRows; ++r) {
				for (int c = 0; c < kCols; ++c) {
					if (c + 1 < kCols) addE(vid(r, c), vid(r, c + 1));
					if (r + 1 < kRows) addE(vid(r, c), vid(r + 1, c));
					if (r + 1 < kRows && c + 1 < kCols) addE(vid(r, c), vid(r + 1, c + 1));
				}
			}
		}
		return d;
	}

	// The swung pose at time a_t: a nod into the back about the nape, a twist across the shoulders, and a slow
	// flutter that moves the lower strands in and out.
	void DenseDrapePose(const DenseDrape& a_d, float a_t, std::vector<Vec3>& a_out)
	{
		const float nod = 0.02f + 0.045f * std::sin(2.0f * kPi * a_t / 1.4f);
		const float twist = 0.10f * std::sin(2.0f * kPi * a_t / 2.2f);
		const Mat3  rx = RotX(nod);
		const Mat3  rz = RotZ(twist);
		const Vec3  pivot{ 0.0f, -2.0f, 1.0f };
		a_out.resize(a_d.rest.size());
		for (std::size_t i = 0; i < a_d.rest.size(); ++i) {
			const Vec3 rel = a_d.rest[i] - pivot;
			Vec3       p = pivot + rz.MulVec(rx.MulVec(rel));
			Vec3       radial{ p.x, p.y + 1.1f, 0.0f };
			const float rl = radial.Length();
			if (rl > 1e-4f) {
				p += radial * (a_d.flutterAmp[i] * std::sin(a_d.flutterPhase[i] + 2.0f * kPi * a_t / 0.9f) / rl);
			}
			a_out[i] = p;
		}
	}

	// The relax works on separate locks at the same time: each has to come out as it does on its own.
	void Test_Physics_RelaxKeepsSeparateLocksApart()
	{
		const DenseDrape  d = MakeDenseDrape();  // two sheets that share no vertex
		const std::size_t n = d.rest.size();
		const std::size_t half = n / 2;
		struct Ctx
		{
			const DenseDrape* d;
			std::size_t       first;
		};
		const auto reproj = [](void* a_raw, std::uint32_t a_v, Vec3& a_ioP) {
			const auto*       c = static_cast<const Ctx*>(a_raw);
			const std::size_t v = c->first + a_v;
			(void)ClampDrapeToBody(c->d->col, c->d->weight[v], c->d->side[v], kDrapeMargin, a_ioP);
		};
		std::array<std::vector<MeshEdge>, 2> edges;
		for (const auto& e : d.edges) {
			const std::size_t s = e.u < half ? 0 : 1;
			Require((e.v < half ? 0u : 1u) == s, "The two sheets must not be connected");
			const auto first = static_cast<std::uint32_t>(s * half);
			edges[s].push_back({ e.u - first, e.v - first, e.restLen });
		}

		EdgeRelaxScratch                together;
		std::array<EdgeRelaxScratch, 2> alone;
		std::vector<Vec3>               pushed;
		std::vector<std::uint8_t>       collided(n);
		std::size_t                     moved = 0;
		for (int f = 0; f < 40; ++f) {
			DenseDrapePose(d, static_cast<float>(f) / 20.0f, pushed);
			for (std::size_t i = 0; i < n; ++i) {
				collided[i] = ClampDrapeToBody(d.col, d.weight[i], d.side[i], kDrapeMargin, pushed[i]) ? 1 : 0;
			}
			auto both = pushed;
			Ctx  ctx{ &d, 0 };
			(void)RelaxCollisionEdgeStretch(
				both, d.rest, d.weight, d.side, d.edges, collided, d.col.torsoOrigin, d.col.torsoFwd, d.col.torsoRight, d.col.torsoUp, reproj, &ctx, together);
			std::size_t movedAlone = 0;
			for (std::size_t s = 0; s < 2; ++s) {
				const auto part = [&](const auto& a_all) { return std::remove_cvref_t<decltype(a_all)>(a_all.begin() + s * half, a_all.begin() + (s + 1) * half); };
				auto       one = part(pushed);
				Ctx        own{ &d, s * half };
				(void)RelaxCollisionEdgeStretch(
					one, part(d.rest), part(d.weight), part(d.side), edges[s], part(collided), d.col.torsoOrigin, d.col.torsoFwd, d.col.torsoRight, d.col.torsoUp, reproj, &own, alone[s]);
				movedAlone += alone[s].movedVerts.size();
				for (std::size_t i = 0; i < half; ++i) {
					const Vec3& a = one[i];
					const Vec3& b = both[s * half + i];
					Require(a.x == b.x && a.y == b.y && a.z == b.z, "A lock relaxed next to another one must come out as it does alone");
				}
			}
			Require(together.movedVerts.size() == movedAlone, "Every moved vertex must be reported once");
			moved += movedAlone;
		}
		Require(moved > 0, "The sheets must tear for this to mean anything");
	}

	void Test_Physics_DenseDrapedSheetRelaxBenchmark()
	{
		const DenseDrape d = MakeDenseDrape();
		const std::size_t n = d.rest.size();

		struct Ctx
		{
			const DenseDrape* d;
		} ctx{ &d };
		auto reproj = [](void* a_raw, std::uint32_t a_v, Vec3& a_ioP) {
			const auto* c = static_cast<const Ctx*>(a_raw);
			(void)ClampDrapeToBody(c->d->col, c->d->weight[a_v], c->d->side[a_v], kDrapeMargin, a_ioP);
		};

		const Vec3 torsoOrigin = d.col.torsoOrigin;
		const Vec3 torsoFwd = d.col.torsoFwd;
		const Vec3 torsoRight = d.col.torsoRight;
		const Vec3 torsoUp = d.col.torsoUp;

		EdgeRelaxScratch          scratch;
		std::vector<Vec3>         input;
		std::vector<Vec3>         pushed;
		std::vector<Vec3>         work;
		std::vector<Vec3>         final;
		std::vector<std::uint8_t> collided(n, 0);

		constexpr int kWarmup = 5;
		constexpr int kFrames = 180;
		std::vector<double> frameMs;
		double        totalMs = 0.0;
		double        maxMs = 0.0;
		int           ranFrames = 0;
		std::size_t   seedSum = 0;
		std::size_t   movedSum = 0;
		std::size_t   stretchedBefore = 0;
		std::size_t   stretchedAfter = 0;
		float         worstRatioAfter = 0.0f;
		float         worstClip = 0.0f;
		float         worstClipPushed = 0.0f;

		const auto stretchedEdges = [&](const std::vector<Vec3>& a_p, float* a_worst) {
			std::size_t count = 0;
			for (const auto& e : d.edges) {
				if (d.weight[e.u] <= 1e-4f && d.weight[e.v] <= 1e-4f) {
					continue;
				}
				const float ratio = (a_p[e.v] - a_p[e.u]).Length() / e.restLen;
				if (ratio > 1.30f) {
					++count;
				}
				if (a_worst) {
					*a_worst = (std::max)(*a_worst, ratio);
				}
			}
			return count;
		};

		for (int f = 0; f < kWarmup + kFrames; ++f) {
			const float t = static_cast<float>(f) / 60.0f;
			DenseDrapePose(d, t, input);
			pushed = input;
			std::size_t seeds = 0;
			for (std::size_t i = 0; i < n; ++i) {
				collided[i] = ClampDrapeToBody(d.col, d.weight[i], d.side[i], kDrapeMargin, pushed[i]) ? 1 : 0;
				seeds += collided[i];
			}
			work = pushed;

			const auto t0 = std::chrono::steady_clock::now();
			const bool ran = RelaxCollisionEdgeStretch(
				work, d.rest, d.weight, d.side, d.edges, collided, torsoOrigin, torsoFwd, torsoRight, torsoUp, reproj, &ctx, scratch);
			const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();

			// What MeshUpdater writes: the relaxed position of each reported vertex, the pushed one elsewhere.
			final = pushed;
			if (ran) {
				for (const std::uint32_t v : scratch.movedVerts) {
					final[v] = work[v];
				}
			}
			if (f < kWarmup) {
				continue;
			}
			frameMs.push_back(ms);
			totalMs += ms;
			maxMs = (std::max)(maxMs, ms);
			ranFrames += ran ? 1 : 0;
			seedSum += seeds;
			movedSum += ran ? scratch.movedVerts.size() : 0;
			stretchedBefore += stretchedEdges(pushed, nullptr);
			stretchedAfter += stretchedEdges(final, &worstRatioAfter);

			// How far a fully pushed vertex reaches into the torso margin: after the relax, and as the per-vertex
			// push alone left it (the push gives up after two rounds against the shoulder domes, so it can leave a
			// little).
			for (std::size_t i = 0; i < n; ++i) {
				if (d.weight[i] < 0.999f) {
					continue;
				}
				float sd = 0.0f;
				Vec3  nrm{};
				if (EvalTorsoSurfaceSignedDist(final[i], d.col, sd, nrm)) {
					worstClip = (std::max)(worstClip, kDrapeMargin - sd);
				}
				if (EvalTorsoSurfaceSignedDist(pushed[i], d.col, sd, nrm)) {
					worstClipPushed = (std::max)(worstClipPushed, kDrapeMargin - sd);
				}
			}
		}

		std::sort(frameMs.begin(), frameMs.end());
		std::printf(
			"  [Bench] dense drape relax: %zu verts, %zu edges | avg %.3f ms, median %.3f, p95 %.3f, max %.3f | "
			"ran %d/%d frames | avg seeds %zu, avg moved %zu | edges >1.3x: %zu before, %zu after (worst %.2fx) | "
			"worst margin intrusion %.3f (push alone %.3f)\n",
			n, d.edges.size(), totalMs / kFrames, frameMs[frameMs.size() / 2], frameMs[frameMs.size() * 95 / 100], maxMs,
			ranFrames, kFrames, seedSum / kFrames, movedSum / kFrames, stretchedBefore / kFrames, stretchedAfter / kFrames,
			worstRatioAfter, worstClip, worstClipPushed);

		Require(ranFrames > kFrames / 4, "The draped sheet must tear at the collar often enough to exercise the relax");
		Require(stretchedAfter * 10 < stretchedBefore * 6, "The relax must take out most of the edges the body push over-stretched");
		Require(worstRatioAfter < 3.0f, "No edge of the relaxed sheet may stay torn past three times its rest length");
		Require(worstClip <= worstClipPushed + 0.02f, "The relax must never leave hair deeper in the body than the push did");
	}

	void Test_Physics_HelmetShellDoesNotPushInteriorNodesOutward()
	{
		AnalyzedHairAsset asset;
		asset.cacheKey = 404;
		asset.regime = HairRegime::kLongRegion;

		GuideChain c;
		c.id = 0;
		c.restNodes = {
			{ 0.0f, -6.5f, 8.0f },
			{ 0.0f, -6.8f, 1.0f },
			{ 0.0f, -7.0f, -5.0f },
			{ 0.0f, -7.2f, -12.0f }
		};
		for (std::size_t i = 0; i + 1 < c.restNodes.size(); ++i) {
			c.segmentLengths.push_back((c.restNodes[i + 1] - c.restNodes[i]).Length());
		}
		c.nodeStiffness.assign(c.restNodes.size(), 0.7f);
		c.nodeRadius.assign(c.restNodes.size(), 1.0f);
		asset.chains.push_back(std::move(c));

		ColliderSet col;
		col.head = { true, { 0.0f, 2.5f, 5.0f }, { 6.5f, 7.0f, 6.0f } };
		Transform headWorld{};

		HairPhysicsInstance sim;
		sim.Initialize(asset, col, headWorld);

		// Oversized helmet shell (like a horned/brimmed helmet) whose interior encloses node 1 (z=1) & node 2 (z=-5)
		HeadgearOverride hg;
		hg.active = true;
		hg.hasHelmetShell = true;
		hg.helmetShell = { true, { 0.0f, 2.0f, 4.5f }, { 10.5f, 11.5f, 10.0f } };
		hg.helmetRimMinZ = -6.0f;
		hg.chainNodePins = { { 1.0f, 0.4f, 0.0f, 0.0f } };
		hg.chainFittedRestNodes = { asset.chains[0].restNodes };
		sim.SetHeadgearOverride(hg, col);

		SolverConfig cfg;
		for (int f = 0; f < 30; ++f) {
			sim.Step(1.0f / 60.0f, headWorld, col, cfg);
		}
		const auto& nodes = sim.GetChainCurrentNodes(0);
		// Node 1 & Node 2 started inside the oversized shell (y = -6.8, -7.0): must NOT be blasted outward to y < -9.5!
		Require(nodes[1].y > -7.8f, "Helmet shell must not push interior/under-rim node 1 outward");
		Require(nodes[2].y > -8.2f, "Helmet shell must not push interior/under-rim node 2 outward");
	}

	void Test_Physics_FinalizeTorsoGridRejectsPauldronHornsAndPreservesCollars()
	{
		constexpr std::size_t kCols = TorsoSurfaceGrid::kThetaCols;
		constexpr float       kTwoPi = 2.0f * kPi;

		auto makeBaseTorsoWithNeck = [&]() -> TorsoSurfaceGrid {
			TorsoSurfaceGrid g{};
			g.radii.fill(0.0f);
			g.centerX.fill(0.0f);
			g.centerY.fill(0.0f);
			g.spineFwdOffset.fill(0.0f);
			// Closed torso rows z = -50..-4 (rows 0..23)
			for (std::size_t r = 0; r <= 23; ++r) {
				for (std::size_t c = 0; c < kCols; ++c) {
					g.radii[r * kCols + c] = 12.5f;
				}
			}
			// Bare back/side neck at z = -2..0 (rows 24..25), open front neckline (sin > 0.3)
			for (std::size_t r = 24; r <= 25; ++r) {
				for (std::size_t c = 0; c < kCols; ++c) {
					const float theta = -kPi + static_cast<float>(c) * (kTwoPi / static_cast<float>(kCols));
					if (std::sin(theta) <= 0.3f) {
						g.radii[r * kCols + c] = 4.8f;
					}
				}
			}
			return g;
		};

		// Case A: Dragonscale-like isolated left/right pauldron horns at z = +2..+4 (cols 0..2 & 16..18)
		{
			TorsoSurfaceGrid g = makeBaseTorsoWithNeck();
			for (std::size_t r : { std::size_t{ 26 }, std::size_t{ 27 } }) {
				for (std::size_t c : { std::size_t{ 0 }, std::size_t{ 1 }, std::size_t{ 2 },
				                       std::size_t{ 16 }, std::size_t{ 17 }, std::size_t{ 18 } }) {
					g.radii[r * kCols + c] = 12.0f;
				}
			}
			FinalizeTorsoSurfaceGrid(g, 5.0f);
			Require(g.valid, "Finalized Dragonscale grid must be valid");
			Require(g.activeZMax <= 0.01f && CollarMaskLift(g, -1) <= 0.01f,
				"Isolated left/right pauldron horns must not raise activeZMax or CollarMaskLift above z = 0");
			Require(g.radii[26 * kCols + 9] < 0.5f && g.radii[27 * kCols + 9] < 0.5f,
				"Pauldron horns must never bridge a floating wall across the open back of the neck");
			Require(g.radii[25 * kCols + 9] <= 5.2f,
				"Back neck radius at z = 0 must remain close to the real bare neck (~4.8)");
			Require(g.radii[25 * kCols + 27] < 0.5f,
				"Open front neckline at z = 0 must not extrude lower chest radii upward into open air");
		}

		// Case B: Genuine high back collar wrapping cols 5..13 at z = +2.0 (with 1-col interior gap at col 9)
		{
			TorsoSurfaceGrid g = makeBaseTorsoWithNeck();
			for (std::size_t c = 5; c <= 13; ++c) {
				if (c != 9) {
					g.radii[26 * kCols + c] = 6.8f;
				}
			}
			FinalizeTorsoSurfaceGrid(g, 5.0f);
			Require(g.valid && g.activeZMax >= 1.99f && CollarMaskLift(g, -1) >= 1.99f,
				"Genuine high back collar must preserve activeZMax = +2.0 and CollarMaskLift for back hair");
			Require(g.radii[26 * kCols + 9] >= 6.0f,
				"Small 1-column interior gap inside a genuine back collar must be smoothly filled");
			Require(g.radii[26 * kCols + 27] < 0.5f,
				"High back collar must not bridge across to the open front throat/chin");
		}

		// Case C: Bare body whose mesh stops at z = -6 (row 22) must smoothly nape-taper to neckR at z = 0
		{
			TorsoSurfaceGrid g{};
			g.radii.fill(0.0f);
			for (std::size_t r = 0; r <= 22; ++r) {
				for (std::size_t c = 0; c < kCols; ++c) {
					g.radii[r * kCols + c] = 11.0f;
				}
			}
			FinalizeTorsoSurfaceGrid(g, 3.8f);
			Require(g.valid && std::abs(g.activeZMax) < 0.01f,
				"Bare torso ending at z = -6 must nape-taper up to activeZMax = 0");
			Require(g.radii[25 * kCols + 9] <= 4.1f && g.radii[25 * kCols + 9] >= 3.5f,
				"Nape taper at z = 0 must converge smoothly to neckRadius");
			Require(g.radii[25 * kCols + 27] < 0.5f,
				"Nape taper must leave open front chin/throat empty");
		}
	}

	void Test_Physics_TorsoTopCapProjectionContinuousNoShelfCliff()
	{
		ColliderSet col{};
		col.torsoValid = true;
		col.torsoOrigin = { 0.0f, -1.4f, -7.3f };
		col.torsoRight = { 1.0f, 0.0f, 0.0f };
		col.torsoFwd = { 0.0f, 1.0f, 0.0f };
		col.torsoUp = { 0.0f, 0.0f, 1.0f };

		auto& g = col.torsoSurface;
		g.valid = true;
		g.activeZMin = -46.0f;
		g.activeZMax = 2.0f;
		g.centerX.fill(0.0f);
		g.centerY.fill(0.0f);
		g.radii.fill(10.0f);
		g.maxRadius = 10.0f;

		// Sweep continuously across the top cap zt = +2.6 -> -6.0 at r = 4.0 (6u inside the cylinder)
		Vec3 prevOut{};
		for (int i = 0; i <= 43; ++i) {
			const float zt = 2.6f - static_cast<float>(i) * 0.2f;
			const Vec3  orig = col.torsoOrigin + Vec3{ 0.0f, -4.0f, zt };
			Vec3        p = orig;
			const bool  hit = ProjectPointOutsideTorsoSurfaceDirectional(p, col, 0.50f, -1, true);
			if (zt <= 2.49f) {
				Require(hit, "Point inside torso top-cap margin must project outside");
				float sdAfter = 0.0f;
				Vec3  nAfter{};
				Require(EvalTorsoSurfaceSignedDist(p, col, sdAfter, nAfter), "Projected point valid");
				Require(sdAfter >= 0.45f, "Top-cap beveled projection must maintain strict outside clearance");
			}
			if (zt <= -1.0f) {
				Require(std::abs(p.z - orig.z) < 1e-4f,
					"Below the 2.8u top-rim bevel band, torso projection must remain purely horizontal with zero Z-shift");
			}
			if (i > 0) {
				const float jump = (p - prevOut).Length();
				Require(jump < 1.35f,
					"Sweep across zt == activeZMax must be continuous with no horizontal shelf teleport cliff");
			}
			prevOut = p;
		}
	}

	void Test_Physics_LookingUpBackHairDrapesSmoothlyWithoutSpineDive()
	{
		// Realistic Dragonscale-profile torso (backR=14.2->10.5, neckR=5.0, activeZMax=0.0) at arbitrary head pitch
		auto makeDragonscaleCol = [](float a_pitchDeg) -> ColliderSet {
			const float totalLeanRad = (7.7f + a_pitchDeg) * kPi / 180.0f;
			const float s = std::sin(totalLeanRad);
			const float c = std::cos(totalLeanRad);

			ColliderSet col{};
			col.head = { true, { 0.0f, 2.47f, 5.18f }, { 6.31f, 7.51f, 6.17f } };
			col.torsoValid = true;
			col.torsoOrigin = { 0.0f, -1.4f, -7.3f };
			col.torsoRight = { 1.0f, 0.0f, 0.0f };
			col.torsoUp = { 0.0f, s, c };
			col.torsoFwd = { 0.0f, c, -s };

			auto& g = col.torsoSurface;
			g.valid = true;
			g.activeZMin = -50.0f;
			g.activeZMax = 0.0f;
			g.centerX.fill(0.0f);
			g.centerY.fill(0.0f);
			g.spineFwdOffset.fill(0.0f);
			constexpr float kTwoPi = 2.0f * kPi;
			float           maxR = 0.0f;
			for (std::size_t r = 0; r < TorsoSurfaceGrid::kZRows; ++r) {
				const float zt = TorsoSurfaceGrid::kZMin + static_cast<float>(r) * TorsoSurfaceGrid::kZStep;
				if (zt > 0.0f) {
					continue;
				}
				const float tNeck = std::clamp(-zt / 6.0f, 0.0f, 1.0f);
				const float fwdOff = (zt >= -6.0f) ? (1.3f * tNeck) : 4.0f;
				const float rBack = (zt >= -6.0f) ? (5.0f + 9.2f * tNeck) : ((zt >= -18.0f) ? 13.5f : 10.5f);
				const float rFront = (zt >= -6.0f) ? (5.0f + 5.7f * tNeck) : 12.0f;
				const float rSide = (zt >= -6.0f) ? (5.0f + 7.0f * tNeck) : 11.5f;
				g.spineFwdOffset[r] = fwdOff;
				g.centerY[r] = fwdOff;
				for (std::size_t ci = 0; ci < TorsoSurfaceGrid::kThetaCols; ++ci) {
					const float th = -kPi + static_cast<float>(ci) * (kTwoPi / static_cast<float>(TorsoSurfaceGrid::kThetaCols));
					const float ry = (std::sin(th) >= 0.0f) ? rFront : rBack;
					const float val = (rSide * ry) / std::hypot(ry * std::cos(th), rSide * std::sin(th));
					g.radii[r * TorsoSurfaceGrid::kThetaCols + ci] = val;
					maxR = (std::max)(maxR, val);
				}
			}
			g.maxRadius = maxR;
			return col;
		};

		AnalyzedHairAsset asset;
		asset.cacheKey = 505;
		asset.regime = HairRegime::kLongRegion;
		GuideChain back;
		back.id = 0;
		back.restNodes = {
			{ 0.0f, -7.8f, 4.0f }, { 0.0f, -8.2f, -6.0f }, { 0.0f, -8.5f, -16.0f },
			{ 0.0f, -8.8f, -26.0f }, { 0.0f, -9.0f, -36.0f }
		};
		for (std::size_t i = 0; i + 1 < back.restNodes.size(); ++i) {
			back.segmentLengths.push_back((back.restNodes[i + 1] - back.restNodes[i]).Length());
		}
		back.nodeStiffness.assign(5, 0.70f);
		back.nodeRadius.assign(5, 0.90f);
		asset.chains.push_back(std::move(back));

		// Smoothly pitch UP +45 deg over 30 frames and hold 90 frames
		const ColliderSet restCol = makeDragonscaleCol(0.0f);
		SolverConfig      cfg;
		Transform         headWorld{};
		HairPhysicsInstance sim;
		sim.Initialize(asset, restCol, headWorld, cfg.collisionMargin);

		ColliderSet   liveCol = restCol;
		StepTelemetry tel{};
		for (int f = 1; f <= 180; ++f) {
			const float frac = (f <= 30) ? (static_cast<float>(f) / 30.0f) : 1.0f;
			const float pitch = 45.0f * frac;
			headWorld.rot = RotX(pitch * kPi / 180.0f);
			liveCol = makeDragonscaleCol(pitch);
			tel = sim.Step(1.0f / 60.0f, headWorld, liveCol, cfg);
		}
		Require(tel.isSleeping, "Looking-up back chain must settle cleanly into sleep");

		const auto& nodes = sim.GetChainCurrentNodes(0);
		float       prevWorldZ = (nodes[0] - liveCol.torsoOrigin).Dot(liveCol.torsoUp);
		for (std::size_t j = 1; j < nodes.size(); ++j) {
			const Vec3  rel = nodes[j] - liveCol.torsoOrigin;
			const float worldY = rel.Dot(liveCol.torsoFwd);
			const float worldZ = rel.Dot(liveCol.torsoUp);
			Require(worldY < -9.0f,
				"Looking-up back hair must hang behind the backplate instead of diving forward into the spine");
			Require(worldZ < prevWorldZ - 4.0f,
				"Looking-up back hair must drape monotonically downward with zero upward folding");
			prevWorldZ = worldZ;

			float sd = 100.0f;
			Vec3  nrm{};
			if (EvalTorsoSurfaceSignedDist(nodes[j], liveCol, sd, nrm)) {
				Require(sd >= 0.30f, "Looking-up back hair nodes must clear the backplate with zero clipping");
			}
		}

		// Also verify looking DOWN -35 deg still drapes smoothly and settles cleanly
		for (int f = 1; f <= 180; ++f) {
			const float frac = (f <= 30) ? (static_cast<float>(f) / 30.0f) : 1.0f;
			const float pitch = 45.0f - 80.0f * frac;
			headWorld.rot = RotX(pitch * kPi / 180.0f);
			liveCol = makeDragonscaleCol(pitch);
			tel = sim.Step(1.0f / 60.0f, headWorld, liveCol, cfg);
		}
		Require(tel.isSleeping, "Looking-down back chain must also settle cleanly into sleep");
		const auto& downNodes = sim.GetChainCurrentNodes(0);
		for (std::size_t j = 2; j < downNodes.size(); ++j) {
			float sd = 100.0f;
			Vec3  nrm{};
			if (EvalTorsoSurfaceSignedDist(downNodes[j], liveCol, sd, nrm)) {
				Require(sd >= 0.30f, "Looking-down back hair must remain clear of the torso surface");
			}
		}
	}

	void Test_Physics_ShortStrandLayeredCardsNoWalkPokeThrough()
	{
		// End-to-end test reproducing layered ShortStrand hair (like 0WithinaDream2) while walking forward:
		// radially tucked inner crown and mid-head floating cards must stay cleanly underneath their covering
		// outer cards instead of swinging out of phase and poking through.
		HairMeshInput in;
		in.shapeName = "WalkLayeredShortStrand";
		in.hasHeadEllipsoid = true;
		in.headCenter = { -0.01f, 2.47f, 5.18f };
		in.headRadii = { 6.31f, 7.51f, 6.17f };

		struct Strip { std::uint32_t start; int rows; int cols; };
		auto addStrip = [&](float a_x, float a_yBase, float a_zTop, float a_zBot, float a_w, int a_rows, int a_cols) -> Strip {
			const auto start = static_cast<std::uint32_t>(in.headVerts.size());
			for (int r = 0; r < a_rows; ++r) {
				const float t = static_cast<float>(r) / static_cast<float>(a_rows - 1);
				const float z = a_zTop + (a_zBot - a_zTop) * t;
				float       y = a_yBase - 0.8f * t;
				if (z > 4.0f) {
					const float tc = std::clamp((z - 4.0f) / 8.0f, 0.0f, 1.0f);
					y += tc * tc * 4.5f;
				}
				for (int c = 0; c < a_cols; ++c) {
					const float u = static_cast<float>(c) / static_cast<float>(a_cols - 1) - 0.5f;
					in.headVerts.push_back({ a_x + u * a_w, y, z });
				}
			}
			for (int r = 0; r + 1 < a_rows; ++r) {
				for (int c = 0; c + 1 < a_cols; ++c) {
					const auto a = start + static_cast<std::uint32_t>(r * a_cols + c);
					const auto b = a + 1;
					const auto d = a + static_cast<std::uint32_t>(a_cols);
					const auto e = d + 1;
					in.triIndices.insert(in.triIndices.end(), { a, d, b, b, d, e });
				}
			}
			return { start, a_rows, a_cols };
		};

		const Strip outerL = addStrip(-3.0f, -8.8f, 11.5f, -20.5f, 3.4f, 40, 5);
		const Strip outerC = addStrip( 0.0f, -9.0f, 11.5f, -21.0f, 3.4f, 40, 5);
		const Strip outerR = addStrip( 3.0f, -8.8f, 11.5f, -20.5f, 3.4f, 40, 5);
		const Strip innerFloatL = addStrip(-3.0f, -8.1f,  0.5f, -19.5f, 2.6f, 28, 4);
		const Strip innerCrownR = addStrip( 3.0f, -8.0f, 11.0f, -19.5f, 2.6f, 38, 4);
		(void)outerC;

		const auto asset = AnalyzeHair(in);
		Require(asset->regime == HairRegime::kShortStrand, "Walk layered fixture must use kShortStrand");

		auto makeLightArmorCol = [](float a_leanDeg) -> ColliderSet {
			const float rad = a_leanDeg * kPi / 180.0f;
			ColliderSet col{};
			col.head = { true, { -0.01f, 2.47f, 5.18f }, { 6.31f, 7.51f, 6.17f } };
			col.torsoValid = true;
			col.torsoOrigin = { 0.0f, -1.4f, -7.3f };
			col.torsoRight = { 1.0f, 0.0f, 0.0f };
			col.torsoUp = { 0.0f, std::sin(rad), std::cos(rad) };
			col.torsoFwd = { 0.0f, std::cos(rad), -std::sin(rad) };
			auto& g = col.torsoSurface;
			g.valid = true;
			g.activeZMin = -50.0f;
			g.activeZMax = 0.0f;
			g.centerX.fill(0.0f);
			g.centerY.fill(0.0f);
			g.spineFwdOffset.fill(0.0f);
			constexpr float kTwoPi = 2.0f * kPi;
			float           maxR = 0.0f;
			for (std::size_t r = 0; r < TorsoSurfaceGrid::kZRows; ++r) {
				const float zt = TorsoSurfaceGrid::kZMin + static_cast<float>(r) * TorsoSurfaceGrid::kZStep;
				if (zt > 0.0f) continue;
				const float tn = std::clamp(-zt / 6.0f, 0.0f, 1.0f);
				const float fwdOff = (zt >= -6.0f) ? (2.7f * tn) : 4.6f;
				const float rBack = (zt >= -6.0f) ? (4.9f + 4.3f * tn) : 11.1f;
				const float rFront = (zt >= -6.0f) ? (4.9f + 5.5f * tn) : 10.8f;
				const float rSide = (zt >= -6.0f) ? (4.9f + 5.1f * tn) : 10.2f;
				g.spineFwdOffset[r] = fwdOff;
				g.centerY[r] = fwdOff;
				for (std::size_t ci = 0; ci < TorsoSurfaceGrid::kThetaCols; ++ci) {
					const float th = -kPi + static_cast<float>(ci) * (kTwoPi / static_cast<float>(TorsoSurfaceGrid::kThetaCols));
					const float ry = (std::sin(th) >= 0.0f) ? rFront : rBack;
					const float val = (rSide * ry) / std::hypot(ry * std::cos(th), rSide * std::sin(th));
					g.radii[r * TorsoSurfaceGrid::kThetaCols + ci] = val;
					maxR = (std::max)(maxR, val);
				}
			}
			g.maxRadius = maxR;
			return col;
		};

		const ColliderSet   restCol = makeLightArmorCol(7.7f);
		SolverConfig        cfg;
		cfg.idleMotion = 1.0f;
		Transform           headWorld{};
		HairPhysicsInstance sim;
		sim.Initialize(*asset, restCol, headWorld, cfg.collisionMargin);

		std::vector<float> restTorsoSD(in.headVerts.size(), 0.0f);
		{
			Vec3 dn{};
			for (std::size_t v = 0; v < in.headVerts.size(); ++v) {
				float sd = 0.0f;
				if (EvalTorsoSurfaceSignedDist(in.headVerts[v], restCol, sd, dn)) {
					restTorsoSD[v] = sd;
				}
			}
		}

		auto sampleCenterY = [](const Strip& a_s, const std::vector<Vec3>& a_p, float a_z, float& a_outY) -> bool {
			const int mc = a_s.cols / 2;
			for (int r = 0; r + 1 < a_s.rows; ++r) {
				const Vec3& p0 = a_p[a_s.start + static_cast<std::uint32_t>(r * a_s.cols + mc)];
				const Vec3& p1 = a_p[a_s.start + static_cast<std::uint32_t>((r + 1) * a_s.cols + mc)];
				if ((p0.z >= a_z && p1.z <= a_z) || (p0.z <= a_z && p1.z >= a_z)) {
					const float dz = p1.z - p0.z;
					const float t = (std::abs(dz) > 1e-4f) ? std::clamp((a_z - p0.z) / dz, 0.0f, 1.0f) : 0.5f;
					a_outY = p0.y + (p1.y - p0.y) * t;
					return true;
				}
			}
			return false;
		};

		float worstFloatPoke = -99.0f;
		float worstCrownPoke = -99.0f;
		for (int f = 1; f <= 120; ++f) {
			const float t = static_cast<float>(f) / 60.0f;
			const float ramp = std::clamp(t / 0.35f, 0.0f, 1.0f);
			const float stride = t * 2.0f * kPi * 1.85f;
			headWorld.pos = { 0.8f * std::sin(stride) * ramp, 120.0f * t, 1.4f * std::sin(stride * 2.0f) * ramp };
			headWorld.rot = RotZ(0.06f * std::sin(stride) * ramp).MulMat(RotX(-0.05f * ramp));
			const ColliderSet liveCol = makeLightArmorCol(7.7f + 6.0f * ramp);
			sim.Step(1.0f / 60.0f, headWorld, liveCol, cfg);

			std::vector<SegmentTransform> segs;
			std::vector<std::uint32_t>    offs;
			sim.ComputeSegmentTransforms(segs, offs);

			std::vector<Vec3> livePos(in.headVerts.size());
			for (std::size_t v = 0; v < in.headVerts.size(); ++v) {
				const auto& b = asset->bindings[v];
				const float pin = std::clamp(b.pinWeight, 0.0f, 1.0f);
				const Vec3& pRest = in.headVerts[v];
				const float sw = std::clamp((2.0f - pRest.z) / 14.0f, 0.0f, 0.85f);
				const Vec3  pBase = pRest + Vec3{ 0.0f, -5.5f * ramp * sw, 0.0f };
				Vec3        pTarget = pBase;
				if (pin < 0.999f && b.influenceCount > 0) {
					Vec3  acc{};
					float ws = 0.0f;
					for (std::uint8_t k = 0; k < b.influenceCount; ++k) {
						const float w = b.weight[k];
						if (w > 1e-5f && b.chainIdx[k] < offs.size()) {
							acc += segs[offs[b.chainIdx[k]] + b.segIdx[k]].TransformPoint(pRest) * w;
							ws += w;
						}
					}
					const Vec3 pSim = (ws > 1e-5f) ? (acc * (1.0f / ws)) : pRest;
					pTarget = pBase * pin + pSim * (1.0f - pin);
				}
				const float ztVert = (pTarget - liveCol.torsoOrigin).Dot(liveCol.torsoUp);
				const float tBody = std::clamp((ztVert - (-1.5f)) / 3.0f, 0.0f, 1.0f);
				const float zoneMask = 1.0f - tBody * tBody * (3.0f - 2.0f * tBody);
				const float tStiff = std::clamp((-1.5f - pRest.z) / 3.0f, 0.0f, 1.0f);
				const float stiffW = tStiff * tStiff * (3.0f - 2.0f * tStiff);
				const float torsoMask = zoneMask * (1.0f - pin * (1.0f - stiffW));
				if (torsoMask > 1e-3f) {
					const float baseM = 0.70f + 0.60f * ramp;
					const float layerP = std::clamp((restTorsoSD[v] - baseM) * 0.18f, 0.0f, 0.45f);
					Vec3        proj = pTarget;
					const bool  inBody = (pRest - liveCol.torsoOrigin).Dot(liveCol.torsoUp) < 1.5f;
					if (ProjectPointOutsideTorsoSurfaceDirectional(proj, liveCol, baseM + layerP, -1, inBody)) {
						pTarget += (proj - pTarget) * torsoMask;
					}
				}
				livePos[v] = pTarget;
			}

			for (int r = 0; r < innerFloatL.rows; ++r) {
				const Vec3& pIn = livePos[innerFloatL.start + static_cast<std::uint32_t>(r * innerFloatL.cols + innerFloatL.cols / 2)];
				float       yOut = 0.0f;
				if (sampleCenterY(outerL, livePos, pIn.z, yOut)) {
					worstFloatPoke = (std::max)(worstFloatPoke, yOut - pIn.y);
				}
			}
			for (int r = 0; r < innerCrownR.rows; ++r) {
				const Vec3& pIn = livePos[innerCrownR.start + static_cast<std::uint32_t>(r * innerCrownR.cols + innerCrownR.cols / 2)];
				float       yOut = 0.0f;
				if (sampleCenterY(outerR, livePos, pIn.z, yOut)) {
					worstCrownPoke = (std::max)(worstCrownPoke, yOut - pIn.y);
				}
			}
		}

		Require(worstFloatPoke < 0.25f,
			"Tucked mid-head floating card must stay underneath its outer covering layer while walking");
		Require(worstCrownPoke < 0.25f,
			"Tucked crown-rooted inner card must stay underneath its outer covering layer while walking");
	}
}

int RunPhysicsSolverTests()
{
	struct TestCase
	{
		const char* name;
		void (*fn)();
	};

	const std::vector<TestCase> tests{
		{ "Physics_RestPoseEquilibriumAndZeroPop", Test_Physics_RestPoseEquilibriumAndZeroPop },
		{ "Physics_HeadTurnInertiaAndSettle", Test_Physics_HeadTurnInertiaAndSettle },
		{ "Physics_FastSnapTurnAndTeleportStability", Test_Physics_FastSnapTurnAndTeleportStability },
		{ "Physics_CapsuleAndEllipsoidCollisionProjection", Test_Physics_CapsuleAndEllipsoidCollisionProjection },
		{ "Physics_BundleLinksMaintainCohesion", Test_Physics_BundleLinksMaintainCohesion },
		{ "Physics_ShortHairShapeHold", Test_Physics_ShortHairShapeHold },
		{ "Physics_VanillaShortHairVisibleMotion", Test_Physics_VanillaShortHairVisibleMotion },
		{ "Physics_IdleSwayKeepsRestingHairAlive", Test_Physics_IdleSwayKeepsRestingHairAlive },
		{ "Physics_MultiBoneInverseSkinningExactness", Test_Physics_MultiBoneInverseSkinningExactness },
		{ "Physics_CurledChainStabilityAndNoOscillation", Test_Physics_CurledChainStabilityAndNoOscillation },
		{ "Physics_JumpVerticalImpulseAndSkullClamp", Test_Physics_JumpVerticalImpulseAndSkullClamp },
		{ "Physics_HeadgearInteropPinningAndClear", Test_Physics_HeadgearInteropPinningAndClear },
		{ "Physics_HeadgearFitOfSeveralMeshesHoldsEveryGuide", Test_Physics_HeadgearFitOfSeveralMeshesHoldsEveryGuide },
		{ "Physics_FaceKeepsHairInFrontOfTheSkin", Test_Physics_FaceKeepsHairInFrontOfTheSkin },
		{ "Physics_BangsSwingWithinTheirLimitAndStayOffTheFace", Test_Physics_BangsSwingWithinTheirLimitAndStayOffTheFace },
		{ "Physics_BangsAreHeldUnderHeadgear", Test_Physics_BangsAreHeldUnderHeadgear },
		{ "Physics_BackHairDistanceSettlesHairOnTheLiveBack", Test_Physics_BackHairDistanceSettlesHairOnTheLiveBack },
		{ "Physics_SteadyForwardRunningFrontAndBackHair", Test_Physics_SteadyForwardRunningFrontAndBackHair },
		{ "Physics_FrontalChestDrapedRestAndChestCollision", Test_Physics_FrontalChestDrapedRestAndChestCollision },
		{ "Physics_BackHairNeverCrossesToFrontUnderDecelAndTorsoTwist", Test_Physics_BackHairNeverCrossesToFrontUnderDecelAndTorsoTwist },
		{ "Physics_ShortStrandMultiChainNoStandingJiggle", Test_Physics_ShortStrandMultiChainNoStandingJiggle },
		{ "Physics_DirectionalBodyProjectionNoClipping", Test_Physics_DirectionalBodyProjectionNoClipping },
		{ "Physics_ShortStrandWalkStartNoCrownParting", Test_Physics_ShortStrandWalkStartNoCrownParting },
		{ "Physics_TorsoSurfaceGridAndArmorDrapeNoClipping", Test_Physics_TorsoSurfaceGridAndArmorDrapeNoClipping },
		{ "Physics_ArmorEquipUnequipLiveTransition", Test_Physics_ArmorEquipUnequipLiveTransition },
		{ "Physics_ArticulatedSpineBendTorsoSurfaceTracking", Test_Physics_ArticulatedSpineBendTorsoSurfaceTracking },
		{ "Physics_UpperHeadUndeformedOverBulkyArmor", Test_Physics_UpperHeadUndeformedOverBulkyArmor },
		{ "Physics_StandingStillSlopedBackZeroClipping", Test_Physics_StandingStillSlopedBackZeroClipping },
		{ "Physics_CenteredTorsoWalkingLeanBackNoClipping", Test_Physics_CenteredTorsoWalkingLeanBackNoClipping },
		{ "RestFrame_BindLeanMappingAndPlausibility", Test_RestFrame_BindLeanMappingAndPlausibility },
		{ "RestFrame_HeadFromPartMeshUsesPositionsNotAnchorRotation", Test_RestFrame_HeadFromPartMeshUsesPositionsNotAnchorRotation },
		{ "RestFrame_ReconstructBindNeckFromSpine2", Test_RestFrame_ReconstructBindNeckFromSpine2 },
		{ "Physics_CollarLiftOnlyForBackHairOverArmorCollars", Test_Physics_CollarLiftOnlyForBackHairOverArmorCollars },
		{ "Physics_BackHairExtraMarginOnlyBehindAndSmooth", Test_Physics_BackHairExtraMarginOnlyBehindAndSmooth },
		{ "Physics_TorsoBackMotionOnlyWhileTheBodyMoves", Test_Physics_TorsoBackMotionOnlyWhileTheBodyMoves },
		{ "Physics_RestDrapeInBindFrameNoFrontFloatOrBackClip", Test_Physics_RestDrapeInBindFrameNoFrontFloatOrBackClip },
		{ "Physics_SmoothCapsuleProjectionNoCliffOrSideStep", Test_Physics_SmoothCapsuleProjectionNoCliffOrSideStep },
		{ "Physics_CollisionEdgeRelaxationEliminatesShoulderRip", Test_Physics_CollisionEdgeRelaxationEliminatesShoulderRip },
		{ "Physics_RelaxKeepsSeparateLocksApart", Test_Physics_RelaxKeepsSeparateLocksApart },
		{ "Physics_DenseDrapedSheetRelaxBenchmark", Test_Physics_DenseDrapedSheetRelaxBenchmark },
		{ "Physics_HelmetShellDoesNotPushInteriorNodesOutward", Test_Physics_HelmetShellDoesNotPushInteriorNodesOutward },
		{ "Physics_FinalizeTorsoGridRejectsPauldronHornsAndPreservesCollars", Test_Physics_FinalizeTorsoGridRejectsPauldronHornsAndPreservesCollars },
		{ "Physics_TorsoTopCapProjectionContinuousNoShelfCliff", Test_Physics_TorsoTopCapProjectionContinuousNoShelfCliff },
		{ "Physics_LookingUpBackHairDrapesSmoothlyWithoutSpineDive", Test_Physics_LookingUpBackHairDrapesSmoothlyWithoutSpineDive },
		{ "Physics_ShortStrandLayeredCardsNoWalkPokeThrough", Test_Physics_ShortStrandLayeredCardsNoWalkPokeThrough }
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

	std::printf("\nPhysicsSolver Summary: %zu/%zu passed\n", tests.size() - static_cast<std::size_t>(failed), tests.size());
	return failed;
}
