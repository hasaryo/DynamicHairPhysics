// Offline tests for the "AMD TressFX" physics mode without the game: finding strands in a hair (src/StrandTracer.*), its numbers
// (src/TressFxPhysics.h), and the strands and the mesh on a software graphics device (src/strands/*, shaders/*).

#include "HairAnalyzer.h"
#include "StrandTracer.h"
#include "TressFxPhysics.h"
#include "strands/Background.h"
#include "strands/MovingHair.h"
#include "strands/OuterSurface.h"
#include "strands/Playback.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <iterator>
#include <limits>
#include <memory>
#include <numbers>
#include <random>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace
{
	namespace Analysis = DynamicHairPhysics::Analysis;
	namespace Math = DynamicHairPhysics::Math;
	namespace Strands = DynamicHairPhysics::Strands;
	namespace TressFx = DynamicHairPhysics::TressFx;
	using SolverConfig = DynamicHairPhysics::Physics::SolverConfig;
	using Strands::Vec2;
	using Strands::Vec3;
	using Strands::Vec4;

	void Require(bool a_is, const std::string& a_message)
	{
		if (!a_is) {
			throw std::runtime_error(a_message);
		}
	}

	constexpr Math::Vec3 kCenter{ 0.0f, 2.5f, 5.2f };
	constexpr Math::Vec3 kRadii{ 6.3f, 7.5f, 6.2f };

	float Far(const Math::Vec3& a, const Math::Vec3& b) { return (a - b).Length(); }
	float Far(const Vec3& a, const Math::Vec3& b) { return Length(a - Vec3{ b.x, b.y, b.z }); }

	struct Hair
	{
		std::vector<Math::Vec3>                            at;
		std::vector<Vec2>                                  uv;
		std::vector<std::uint32_t>                         triangles;
		std::shared_ptr<const Analysis::AnalyzedHairAsset> asset;
		std::uint32_t                                      locks{ 0 }, rows{ 0 };
		static constexpr std::uint32_t                     kColumns = 3;

		[[nodiscard]] Strands::TraceMesh Mesh() const { return { at, uv, triangles, asset.get() }; }
	};

	// Where a lock that begins on the top of the head is after so many units: over the head, then straight down.
	Math::Vec3 OnLock(float a_around, float a_units)
	{
		const Math::Vec3 side{ std::sin(a_around), std::cos(a_around), 0.0f };
		constexpr float  kFrom = 0.95f, kTo = -0.1f;  // radians above the ears
		const float      wide = std::sqrt(std::pow(side.x * kRadii.x, 2.0f) + std::pow(side.y * kRadii.y, 2.0f)) * 1.06f;
		const float      over = (kFrom - kTo) * 6.8f;  // units, about
		const float      angle = std::lerp(kFrom, kTo, std::min(a_units / over, 1.0f));
		return Math::Vec3{ kCenter.x + side.x * wide * std::cos(angle), kCenter.y + side.y * wide * std::cos(angle), kCenter.z + kRadii.z * 1.06f * std::sin(angle) - std::max(a_units - over, 0.0f) };
	}

	// Locks side by side around the back of the head. a_across: their hair is drawn across the texture instead of down.
	Hair MakeHair(float a_length = 26.0f, bool a_across = false, std::uint32_t a_locks = 9)
	{
		Hair out;
		out.locks = a_locks;
		out.rows = 24;
		for (std::uint32_t l = 0; l < a_locks; ++l) {
			const float around = (100.0f + 160.0f * static_cast<float>(l) / static_cast<float>(a_locks - 1)) * std::numbers::pi_v<float> / 180.0f;
			const auto  first = static_cast<std::uint32_t>(out.at.size());
			for (std::uint32_t r = 0; r < out.rows; ++r) {
				const float down = static_cast<float>(r) / static_cast<float>(out.rows - 1);
				const auto  middle = OnLock(around, down * a_length);
				for (std::uint32_t c = 0; c < Hair::kColumns; ++c) {
					const float beside = static_cast<float>(c) - 1.0f;
					out.at.push_back(middle + Math::Vec3{ std::cos(around), -std::sin(around), 0.0f } * (beside * 1.1f));
					const Vec2 texture{ (static_cast<float>(l) + (beside + 1.0f) * 0.45f) / static_cast<float>(a_locks), down };
					out.uv.push_back(a_across ? Vec2{ texture.y, texture.x } : texture);
				}
			}
			for (std::uint32_t r = 0; r + 1 < out.rows; ++r) {
				for (std::uint32_t c = 0; c + 1 < Hair::kColumns; ++c) {
					const std::uint32_t a = first + r * Hair::kColumns + c, b = a + 1, d = a + Hair::kColumns, e = d + 1;
					out.triangles.insert(out.triangles.end(), { a, b, d, b, e, d });
				}
			}
		}
		Analysis::HairMeshInput in;
		in.shapeName = "Test";
		in.headVerts = out.at;
		in.triIndices = out.triangles;
		in.hasHeadEllipsoid = true;
		in.headCenter = kCenter;
		in.headRadii = kRadii;
		out.asset = Analysis::AnalyzeHair(in);
		return out;
	}

	Strands::TracedHair Trace(const Hair& a_hair)
	{
		const auto mesh = a_hair.Mesh();
		return Strands::TraceStrands({ &mesh, 1 }, { kCenter, kRadii });
	}

	std::vector<Vec3> PointsAtRest(const Strands::TracedHair& a_traced, const std::vector<Math::Vec3>& a_at)
	{
		const std::span<const Math::Vec3> mesh{ a_at };
		return a_traced.Points({ &mesh, 1 });
	}

	void CheckHolds(const Strands::TracedHair& a_traced)
	{
		Require(a_traced.places.size() >= a_traced.moving, "Fewer places than those that move");
		for (std::size_t p = 0; p < a_traced.moving; ++p) {
			float whole = 0;
			for (const auto& hold : a_traced.places[p].on) {
				Require(hold.weight >= 0, "A vertex hangs on a strand with less than nothing");
				if (hold.weight > 0) {
					Require(hold.strand < a_traced.StrandCount(), "A vertex hangs on a strand that is not there");
					Require(hold.at >= 0 && hold.at < static_cast<float>(a_traced.pointsPerStrand) - 0.999f, "A vertex hangs past the end of a strand, at " + std::to_string(hold.at));
				}
				whole += hold.weight;
			}
			Require(std::abs(whole - 1) < 1e-3f, "What a vertex hangs on does not come to 1: " + std::to_string(whole));
		}
		for (const auto& mesh : a_traced.moved) {
			for (const auto& moved : mesh) {
				Require(moved.place < a_traced.moving, "A vertex that moves is where nothing does");
			}
		}
		for (const auto& edge : a_traced.edges) {
			Require(edge[0] < a_traced.places.size() && edge[1] < a_traced.places.size() && std::min(edge[0], edge[1]) < a_traced.moving, "An edge without a moving end");
		}
	}

	// Every strand goes down a lock from the head, near its surface, for most of its length.
	void CheckStrands(const Hair& a_hair, const Strands::TracedHair& a_traced, float a_length)
	{
		const auto each = a_traced.pointsPerStrand;
		const auto points = PointsAtRest(a_traced, a_hair.at);
		Require(a_traced.StrandCount() >= a_hair.locks, "A lock has no strand: " + std::to_string(a_traced.StrandCount()) + " strands");
		for (std::uint32_t s = 0; s < a_traced.StrandCount(); ++s) {
			const auto* strand = &points[static_cast<std::size_t>(s) * each];
			float       whole = 0;
			for (std::uint32_t i = 0; i < each; ++i) {
				float least = std::numeric_limits<float>::max();
				for (const auto& at : a_hair.at) {
					least = std::min(least, Far(strand[i], at));
				}
				Require(least < 1.4f, "A strand leaves its lock by " + std::to_string(least));
				whole += i ? Length(strand[i] - strand[i - 1]) : 0;
			}
			Require(strand[0].z > strand[each - 1].z + 0.5f * a_length, "A strand does not go down its lock");
			Require(whole > 0.8f * a_length, "A strand is much shorter than its lock: " + std::to_string(whole));
		}
	}

	void Test_StrandsRunAlongTheTexture()
	{
		const auto hair = MakeHair();
		Require(!hair.asset->chains.empty(), "The analyzer finds nothing to move in the test hair");
		const auto traced = Trace(hair);
		CheckStrands(hair, traced, 26);
		CheckHolds(traced);
		// The lower half of every lock moves.
		std::vector<char> moves(hair.at.size());
		for (const auto& moved : traced.moved[0]) {
			moves[moved.vertex] = 1;
		}
		for (std::size_t v = 0; v < hair.at.size(); ++v) {
			Require(moves[v] || v / Hair::kColumns % hair.rows < hair.rows / 2, "A vertex far down a lock does not move");
		}
	}

	void Test_StrandsFollowATextureDrawnAcross()
	{
		const auto hair = MakeHair(26, true);
		CheckStrands(hair, Trace(hair), 26);
	}

	void Test_StrandsWithoutATexture()
	{
		auto hair = MakeHair();
		hair.uv.clear();
		const auto traced = Trace(hair);
		Require(traced.StrandCount() > 0 && traced.moving > 0, "Hair whose texture is not known does not move");
		CheckHolds(traced);
	}

	void Test_StrandsOfACopyMoveTheSame()
	{
		const auto                            hair = MakeHair();
		const std::vector<Strands::TraceMesh> meshes{ hair.Mesh(), hair.Mesh() };
		const auto                            traced = Strands::TraceStrands(meshes, { kCenter, kRadii });
		CheckHolds(traced);
		Require(!traced.moved[0].empty() && traced.moved[0].size() == traced.moved[1].size(), "A copy of a mesh has other vertices that move");
	}

	void Test_StrandsAreTheSameEveryTime()
	{
		const auto hair = MakeHair();
		const auto a = Trace(hair), b = Trace(hair);
		Require(a.strands == b.strands && a.loose == b.loose && a.edges == b.edges && a.moving == b.moving, "Two looks at the same hair find different strands");
		for (std::size_t p = 0; p < a.places.size(); ++p) {
			for (std::size_t k = 0; k < Strands::TracedHair::kEach; ++k) {
				const auto &x = a.places[p].on[k], &y = b.places[p].on[k];
				Require(x.strand == y.strand && x.at == y.at && x.weight == y.weight, "Two looks at the same hair hang a vertex differently");
			}
		}
	}

	void Test_StrandsGoWhereHeadgearFitsTheHair()
	{
		const auto hair = MakeHair();
		const auto traced = Trace(hair);
		auto       fitted = hair.at;
		for (auto& at : fitted) {
			at = at + Math::Vec3{ 0.5f, -1.0f, 0.25f };
		}
		const auto rest = PointsAtRest(traced, hair.at), moved = PointsAtRest(traced, fitted);
		for (std::size_t i = 0; i < rest.size(); ++i) {
			Require(Length(moved[i] - rest[i] - Vec3{ 0.5f, -1.0f, 0.25f }) < 1e-3f, "A strand does not go with the hair it is in");
		}
	}

	void Test_ShortHairIsShort()
	{
		const auto hair = MakeHair(9);
		const auto traced = Trace(hair);
		Require(traced.strands[static_cast<std::size_t>(Strands::StrandKind::kLong)] == 0, "Short hair has long strands");
	}

	// However many strands there are, it is the same hair: as many as there is room for up to the limit, of the same kinds.
	void Test_AsManyAsAskedFor()
	{
		const auto hair = MakeHair();
		const auto mesh = hair.Mesh();
		const auto kindOf = [](const Strands::TracedHair& a_traced) { return std::ranges::max_element(a_traced.strands) - a_traced.strands.begin(); };
		const auto usual = Strands::TraceStrands({ &mesh, 1 }, { kCenter, kRadii });
		std::size_t before = 0;
		for (const std::uint32_t most : { 8u, 12u, 20u, 1000u }) {
			const auto traced = Strands::TraceStrands({ &mesh, 1 }, { kCenter, kRadii }, { .most = most });
			const std::size_t lines = traced.StrandCount() - traced.joined;
			Require(lines <= most, "There are more strands than asked for");
			Require(traced.StrandCount() >= before, "Asking for more strands gives fewer");
			Require(traced.varied.size() == traced.StrandCount(), "Not every strand has its own ways");
			Require(std::ranges::all_of(traced.varied, [](const auto& v) { return std::abs(v.x) <= 1 && std::abs(v.y) <= 1; }), "A strand differs too much from the others");
			Require(kindOf(traced) == kindOf(usual) && traced.pointsPerStrand == usual.pointsPerStrand && traced.locks == usual.locks && traced.ties.size() == usual.ties.size(), "The number of strands changes what kind of hair it is");
			before = traced.StrandCount();
		}
		Require(before > 20, "There is no more room in the hair than for a few strands");
	}

	void Test_PhysicsNumbers()
	{
		using Kind = Strands::StrandKind;
		const SolverConfig     normal;
		const Strands::Physics own = TressFx::PhysicsFor(Kind::kLong, normal);
		Require(std::abs(own.weight - 1) < 1e-4f && std::abs(own.shock - 0.6f) < 1e-4f && std::abs(own.stiffness - 0.16f) < 1e-4f, "The defaults do not come to the numbers that were measured");
		for (std::size_t kind = 0; kind < Strands::kStrandKinds; ++kind) {
			for (const float motion : { 0.0f, 0.5f, 1.0f, 2.0f }) {
				SolverConfig cfg;
				cfg.shortHairMotion = cfg.bangMotion = motion;
				cfg.gravity = 1200 * motion / 2;
				cfg.inertiaScale = motion;
				cfg.damping = cfg.stiffness = cfg.shortHairStiffness = cfg.bundleStiffness = motion / 2;
				const auto now = TressFx::PhysicsFor(static_cast<Kind>(kind), cfg);
				for (const float share : { now.damping, now.stiffness, now.rootHold, now.rootRange, now.shock, now.bounce, now.cohesion, now.keepOffFace }) {
					Require(share >= 0 && share <= 1, "A number leaves 0..1");
				}
			}
		}
		SolverConfig still;
		still.shortHairMotion = still.bangMotion = 0;
		for (const auto kind : { Kind::kShort, Kind::kStub, Kind::kBangs, Kind::kCrest }) {
			const auto held = TressFx::PhysicsFor(kind, still), off = TressFx::PhysicsFor(kind, normal, false);
			Require(held.rootHold == 1 && held.rootRange == 1 && held.shock == 1, "Short hair with no motion is not held");
			Require(off == held || kind == Kind::kShort || off.rootHold == 1, "Short hair that is switched off is not held");
		}
		Require(TressFx::PhysicsFor(Kind::kLong, still) == own, "Short Hair Motion changes long hair");
		SolverConfig more;
		more.inertiaScale = 1.5f;
		Require(TressFx::PhysicsFor(Kind::kLong, more).shock < own.shock, "More inertia does not make hair lag more");
		more = {};
		more.collisionMargin = 1;
		Require(TressFx::CollisionFor(more).margin > TressFx::CollisionFor(normal).margin && TressFx::MeshMarginFor(more) > TressFx::MeshMarginFor(normal), "A larger collision margin does not keep hair farther off");
	}

	// Results that come 1 to 3 frames late, as they please, of something that moves evenly.
	void Test_PlaybackIsEven()
	{
		constexpr double   kFrame = 1.0 / 60;
		std::mt19937       random(7);
		Strands::Playback  playback;
		std::vector<std::pair<int, int>> onTheWay;  // arrives in frame, was made in frame
		std::vector<Vec4>  shown;
		float              last = 0;
		int                arrives = 0;
		for (int f = 0; f < 600; ++f) {
			const double now = f * kFrame;
			while (!onTheWay.empty() && onTheWay.front().first <= f) {
				auto places = playback.Spare();
				places.assign(3, Vec4{ static_cast<float>(onTheWay.front().second), 0, 0, 0 });
				playback.Add(onTheWay.front().second * kFrame, std::move(places));
				onTheWay.erase(onTheWay.begin());
			}
			if (playback.Show(now, shown)) {
				const float at = shown[0].x;
				Require(at >= last - 1e-3f, "Hair goes back in time");
				Require(at <= static_cast<float>(f) && at >= static_cast<float>(f) - 4.01f, "Hair is shown later than it has to be");
				if (f > 60) {
					Require(std::abs(at - last - 1) < 0.1f, "Hair jerks: it went " + std::to_string(at - last) + " frames in one");
				}
				last = at;
			}
			arrives = std::max(arrives, f + 1 + static_cast<int>(random() % 3));  // never before the one that was asked for earlier
			onTheWay.emplace_back(arrives, f);
		}
		Require(last > 590, "Nothing is shown");
	}

	// One result takes a quarter of a second. Hair stops for that long, and is as close behind as before soon after.
	void Test_PlaybackCatchesUp()
	{
		constexpr double  kFrame = 1.0 / 60;
		Strands::Playback playback;
		std::vector<Vec4> shown;
		int               asked = 0;
		for (int f = 0; f < 400; ++f) {
			const bool stuck = f >= 100 && f < 115;
			for (; !stuck && asked < f - 1; ++asked) {
				playback.Add(asked * kFrame, std::vector<Vec4>(1, Vec4{ static_cast<float>(asked), 0, 0, 0 }));
			}
			const float before = shown.empty() ? 0 : shown[0].x;
			if (playback.Show(f * kFrame, shown) && f > 5) {
				Require(shown[0].x >= before - 1e-3f && shown[0].x - before < 1.2f, "Hair jumps to catch up");
			}
		}
		Require(playback.Late() < 2.1 * kFrame, "Hair stays behind after a hitch, by " + std::to_string(playback.Late() * 1000) + " ms");
	}

	void Test_BackgroundWork()
	{
		const auto wait = [](const auto& a_later) {
			for (int i = 0; i < 2000 && !a_later->Done(); ++i) {
				std::this_thread::sleep_for(std::chrono::milliseconds(1));
			}
			Require(a_later->Done(), "Background work is not done after two seconds");
		};
		const auto good = Strands::Later<std::unique_ptr<int>>::Make([] { return std::make_unique<int>(3); });
		const auto bad = Strands::Later<int>::Make([]() -> int { throw std::runtime_error("no"); });
		wait(good);
		wait(bad);
		Require(good->Error().empty() && *good->Take() == 3, "What was made in the background is lost");
		Require(bad->Error() == "no", "What went wrong in the background is lost");
	}

	// ---- on the graphics card, or what stands in for it ----

	class Card
	{
	public:
		Card()
		{
			const D3D_FEATURE_LEVEL level = D3D_FEATURE_LEVEL_11_0;
			Require(SUCCEEDED(D3D11CreateDevice(nullptr, D3D_DRIVER_TYPE_WARP, nullptr, 0, &level, 1, D3D11_SDK_VERSION, &device, nullptr, &context)), "No software Direct3D device");
			std::string error;
			gpu = Strands::Gpu::Create(device.Get(), error);
			Require(gpu != nullptr, error);
		}
		Strands::ComPtr<ID3D11Device>        device;
		Strands::ComPtr<ID3D11DeviceContext> context;
		std::shared_ptr<const Strands::Gpu>  gpu;
	};

	Strands::Quat Turned(float a_angle) { return { 0, 0, std::sin(a_angle / 2), std::cos(a_angle / 2) }; }  // around the neck

	// A neck and a back: a closed box, wide enough for hair to lie on. In head-bone space of someone who stands straight.
	Strands::ColliderMesh MakeBack()
	{
		Strands::ColliderMesh out;
		const Vec3            low{ -14, -9, -45 }, high{ 14, 3, -11 };
		constexpr int         kCells = 12;
		out.boneCount = 1;
		for (int axis = 0; axis < 3; ++axis) {
			for (const bool top : { false, true }) {
				const auto first = static_cast<std::uint32_t>(out.vertices.size());
				for (int i = 0; i <= kCells; ++i) {
					for (int j = 0; j <= kCells; ++j) {
						const float u = static_cast<float>(i) / kCells, v = static_cast<float>(j) / kCells;
						const Vec3  size = high - low;
						const Vec3  share = axis == 0 ? Vec3{ top ? 1.0f : 0.0f, u, v } : axis == 1 ? Vec3{ v, top ? 1.0f : 0.0f, u } : Vec3{ u, v, top ? 1.0f : 0.0f };
						out.vertices.push_back({ { low.x + size.x * share.x, low.y + size.y * share.y, low.z + size.z * share.z }, 0, { 1, 0, 0, 0 } });
					}
				}
				for (int i = 0; i < kCells; ++i) {
					for (int j = 0; j < kCells; ++j) {
						const std::uint32_t a = first + static_cast<std::uint32_t>(i * (kCells + 1) + j), b = a + 1, c = a + kCells + 1, d = c + 1;
						if (top) {
							out.triangles.insert(out.triangles.end(), { a, c, b, b, c, d });
						} else {
							out.triangles.insert(out.triangles.end(), { a, b, c, b, d, c });
						}
					}
				}
			}
		}
		return out;
	}

	struct Run
	{
		std::vector<std::vector<Vec4>> frames;  // where the places of the hair were, in head-bone space
	};

	// a_turns: radians the character turns to either side, once a second. The body goes with the head.
	Run Simulate(Card& a_card, Strands::MovingHair& a_hair, Strands::MeshCollider* a_body, float a_turns, int a_frames)
	{
		Run  out;
		auto& strands = a_hair.Strands();
		for (int f = 0; f < a_frames; ++f) {
			const float                    time = static_cast<float>(f) / 60;
			Strands::StrandInstance::Frame frame;
			frame.seconds = 1.0f / 60;
			frame.time = time;
			frame.head = { Turned(a_turns * std::sin(time * 6.2832f)), { 0, 0, 120 }, 1 };
			frame.body = { frame.head.rotation, frame.head.position + frame.head.rotation.Rotate({ 0, -4, -29 }), 1 };
			Require(strands.BeginFrame(frame), "There is no head");
			Strands::StrandInstance::Task task{ &strands, a_body };
			if (a_body) {
				const Strands::Mat4 bone = Strands::Mat4::From(frame.head) * strands.WorldToSim();
				a_body->Update(a_card.context.Get(), { &bone, 1 }, strands.Stands());
			}
			Strands::StrandInstance::Simulate(a_card.context.Get(), { &task, 1 });
			a_hair.Meshes().Skin(a_card.context.Get(), strands, a_body, task.restarted, f);
			a_card.context->Flush();
			double            when = -1;
			std::vector<Vec4> places;
			for (int i = 0; i < 20000 && !a_hair.Meshes().Read(a_card.context.Get(), places, when); ++i) {
				std::this_thread::sleep_for(std::chrono::microseconds(100));
			}
			Require(when == f, "The mesh does not come back from the graphics card");
			for (const auto& at : places) {
				Require(std::abs(at.x) < 100 && std::abs(at.y) < 100 && std::abs(at.z) < 100, "The mesh has flown away");
			}
			out.frames.push_back(std::move(places));
		}
		return out;
	}

	struct Worn
	{
		std::shared_ptr<const Strands::TracedHair> traced;
		std::vector<Math::Vec3>                    places;  // where each of them rests

		Worn(const Hair& a_hair, const std::vector<Math::Vec3>& a_at) : traced(std::make_shared<const Strands::TracedHair>(Trace(a_hair)))
		{
			for (const auto& place : traced->places) {
				places.push_back(a_at[place.vertex]);
			}
		}
	};

	float Swing(const Run& a_run, std::size_t a_place, std::size_t a_from)
	{
		Vec3        low{ 1e9f, 1e9f, 1e9f }, high{ -1e9f, -1e9f, -1e9f };
		for (std::size_t f = a_from; f < a_run.frames.size(); ++f) {
			const auto& at = a_run.frames[f][a_place];
			low = Strands::Min(low, { at.x, at.y, at.z });
			high = Strands::Max(high, { at.x, at.y, at.z });
		}
		return Length(high - low);
	}

	Strands::MovingHair Make(Card& a_card, const Worn& a_worn, const std::vector<Math::Vec3>& a_at, const std::vector<float>& a_held)
	{
		const SolverConfig                 cfg;
		const Strands::MovingHair::Resting mesh{ a_at, a_held };
		return { a_card.gpu, a_worn.traced, { &mesh, 1 }, TressFx::PhysicsForAll(cfg), TressFx::CollisionFor(cfg), TressFx::MeshMarginFor(cfg) };
	}

	void Test_HairSwingsAndKeepsItsShape()
	{
		Card        card;
		const auto  hair = MakeHair();
		const Worn  worn(hair, hair.at);
		auto        moving = Make(card, worn, hair.at, {});
		const auto  still = Simulate(card, moving, nullptr, 0, 90);
		float       most = 0, sum = 0;
		for (std::size_t p = 0; p < worn.traced->moving; ++p) {
			const auto& at = still.frames.back()[p];
			most = std::max(most, Far(Vec3{ at.x, at.y, at.z }, worn.places[p]));
			sum += Swing(still, p, 60);
		}
		Require(most < 5, "At rest hair hangs " + std::to_string(most) + " units from how it is styled");
		Require(sum / static_cast<float>(worn.traced->moving) < 0.15f, "Hair does not come to rest");

		const auto turning = Simulate(card, moving, nullptr, 0.7f, 150);
		sum = most = 0;
		for (std::size_t p = 0; p < worn.traced->moving; ++p) {
			sum += Swing(turning, p, 60);
		}
		Require(sum / static_cast<float>(worn.traced->moving) > 1, "Hair does not swing when the character turns");
		// Its triangles stay what they were.
		std::vector<float> stretched;
		for (std::size_t f = 60; f < turning.frames.size(); f += 5) {
			const auto& now = turning.frames[f];
			for (const auto& edge : worn.traced->edges) {
				if (edge[0] < worn.traced->moving && edge[1] < worn.traced->moving) {
					const auto &a = now[edge[0]], &b = now[edge[1]];
					stretched.push_back(Length(Vec3{ a.x - b.x, a.y - b.y, a.z - b.z }) - Far(worn.places[edge[0]], worn.places[edge[1]]));
				}
			}
		}
		std::ranges::sort(stretched);
		Require(stretched[stretched.size() * 99 / 100] < 0.7f, "The mesh tears: an edge in a hundred is " + std::to_string(stretched[stretched.size() * 99 / 100]) + " units longer");
	}

	void Test_HairStaysOutOfTheBody()
	{
		Card       card;
		const auto hair = MakeHair(34);
		const Worn worn(hair, hair.at);
		auto       moving = Make(card, worn, hair.at, {});
		const auto back = MakeBack();
		const Strands::Mat4 upright{};
		const auto outer = Strands::OuterSurface({ &back, 1 }, { &upright, 1 });
		Strands::MeshCollider body(card.gpu, outer);
		body.SetVolume(moving.Strands().Model().Space(1));
		const auto  run = Simulate(card, moving, &body, 0.5f, 150);
		std::size_t inside = 0, all = 0;
		for (std::size_t f = 60; f < run.frames.size(); f += 3) {
			for (std::size_t p = 0; p < worn.traced->moving; ++p, ++all) {
				const auto& at = run.frames[f][p];
				inside += std::abs(at.x) < 13.7f && at.y > -8.7f && at.y < 2.7f && at.z < -11.3f && at.z > -44;
			}
		}
		Require(inside * 200 < all, "Hair is in the body: " + std::to_string(inside) + " of " + std::to_string(all) + " vertices");
	}

	// Headgear that holds the upper half of the hair, and presses the first of its rows into one place.
	void Test_HeadgearHoldsHair()
	{
		Card               card;
		const auto         hair = MakeHair();
		auto               fitted = hair.at;
		std::vector<float> held(fitted.size());
		for (std::uint32_t v = 0; v < fitted.size(); ++v) {
			const std::uint32_t row = v / Hair::kColumns % hair.rows;
			if (row < hair.rows / 2) {
				held[v] = 1;
			}
			if (row < 6) {
				fitted[v] = kCenter + Math::Vec3{ 0, -7.5f, 0 };
			}
		}
		const Worn worn(hair, fitted);
		auto       moving = Make(card, worn, fitted, held);
		const auto run = Simulate(card, moving, nullptr, 0.7f, 120);
		float      free = 0;
		for (std::size_t p = 0; p < worn.traced->moving; ++p) {
			const std::uint32_t row = worn.traced->places[p].vertex / Hair::kColumns % hair.rows;
			const float         swing = Swing(run, p, 60);
			if (row < hair.rows / 2 - 3) {
				Require(swing < 1.0f, "Hair that headgear holds swings by " + std::to_string(swing));
			} else if (row >= hair.rows - 3) {
				free = std::max(free, swing);
			}
		}
		Require(free > 1, "Hair below headgear does not swing");
	}

	void Test_NewNumbersDoNotRestartHair()
	{
		Card         card;
		const auto   hair = MakeHair();
		const Worn   worn(hair, hair.at);
		auto         moving = Make(card, worn, hair.at, {});
		(void)Simulate(card, moving, nullptr, 0, 60);
		SolverConfig heavy;
		heavy.gravity = 800;
		moving.SetPhysics(TressFx::PhysicsForAll(heavy));
		Require(moving.Strands().Ready(), "New numbers have hair settle again");
		(void)Simulate(card, moving, nullptr, 0, 10);
	}
}

int RunStrandTests()
{
	struct Case
	{
		const char* name;
		void (*run)();
	};
	const Case cases[]{
		{ "Strands_RunAlongTheTexture", Test_StrandsRunAlongTheTexture },
		{ "Strands_FollowATextureDrawnAcross", Test_StrandsFollowATextureDrawnAcross },
		{ "Strands_WithoutATexture", Test_StrandsWithoutATexture },
		{ "Strands_OfACopyMoveTheSame", Test_StrandsOfACopyMoveTheSame },
		{ "Strands_AreTheSameEveryTime", Test_StrandsAreTheSameEveryTime },
		{ "Strands_GoWhereHeadgearFitsTheHair", Test_StrandsGoWhereHeadgearFitsTheHair },
		{ "Strands_ShortHairIsShort", Test_ShortHairIsShort },
		{ "Strands_AsManyAsAskedFor", Test_AsManyAsAskedFor },
		{ "Strands_PhysicsNumbers", Test_PhysicsNumbers },
		{ "Strands_PlaybackIsEven", Test_PlaybackIsEven },
		{ "Strands_PlaybackCatchesUp", Test_PlaybackCatchesUp },
		{ "Strands_BackgroundWork", Test_BackgroundWork },
		{ "Strands_HairSwingsAndKeepsItsShape", Test_HairSwingsAndKeepsItsShape },
		{ "Strands_HairStaysOutOfTheBody", Test_HairStaysOutOfTheBody },
		{ "Strands_HeadgearHoldsHair", Test_HeadgearHoldsHair },
		{ "Strands_NewNumbersDoNotRestartHair", Test_NewNumbersDoNotRestartHair },
	};
	std::printf("\n=== Strand Tests (AMD TressFX mode) ===\n");
	int passed = 0, failed = 0;
	for (const auto& test : cases) {
		try {
			test.run();
			std::printf("[PASS] %s\n", test.name);
			++passed;
		} catch (const Strands::GpuError& e) {
			std::printf("[FAIL] %s: no %s (error %08X)\n", test.name, e.what, static_cast<unsigned>(e.result));
			++failed;
		} catch (const std::exception& e) {
			std::printf("[FAIL] %s: %s\n", test.name, e.what());
			++failed;
		}
	}
	std::printf("=== Strand Results: %d passed, %d failed ===\n", passed, failed);
	return failed;
}
