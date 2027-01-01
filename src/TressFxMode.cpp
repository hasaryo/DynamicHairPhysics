#include "TressFxMode.h"

#include "CharacterMesh.h"
#include "Settings.h"
#include "StrandHairCompat.h"
#include "TressFxPhysics.h"
#include "strands/Background.h"
#include "strands/GpuTimer.h"
#include "strands/OuterSurface.h"
#include "strands/Playback.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <format>
#include <limits>
#include <mutex>

namespace DynamicHairPhysics::TressFx
{
	using Strands::GpuError;
	using Strands::Later;
	using Strands::Mat4;
	using Strands::MeshCollider;
	using Strands::MovingHair;
	using Strands::StrandInstance;
	using Strands::Vec3;
	using Strands::Vec4;

	namespace
	{
		constexpr float         kAnchorReach = 1000;    // units; past this the anchor moves along
		constexpr std::uint32_t kLookEvery = 15;        // frames between checks for a change of clothes
		constexpr std::uint32_t kGone = 10;             // frames without being moved after which it does not matter what happened in them
		constexpr int           kSettling = 6;          // steps a frame for hair that is new
		constexpr float         kPixel = 0.13f / 150;   // units, of what is one unit away, on a common screen
		constexpr float         kAsBefore = 1.15f;      // times nearer or farther: not enough to move by other rules
		constexpr float         kFade = 0.25f;          // seconds to take over from this mod's own solver
		constexpr float         kSteady = 0.2f;         // seconds: a slider that is being dragged is not
		constexpr float         kFullWind = 550;        // units/s^2 when the sky's wind is at its strongest: as in StrandHair
		constexpr std::size_t   kMostOthers = 8;        // heads besides the player's
		constexpr std::uint32_t kForgotten = 600;       // frames without being asked for after which it is made anew
		constexpr std::size_t   kMostTraces = 24;       // hairstyles whose strands are remembered
		constexpr float         kFarthest = 400;        // units from the head: no hair gets there
		constexpr int           kMostRestarts = 3;      // of hair that did
		constexpr std::uint32_t kTellEvery = 7200;      // frames: what it costs, for the log

		using Clock = std::chrono::steady_clock;
		double Milliseconds(Clock::time_point a_since) { return std::chrono::duration<double, std::milli>(Clock::now() - a_since).count(); }

		struct Device
		{
			std::shared_ptr<const Strands::Gpu> gpu;
			ID3D11DeviceContext*                context{ nullptr };
			std::unique_ptr<Strands::GpuTimer>  timer;
		};

		// Null when the graphics card cannot do it.
		const Device* GetDevice()
		{
			static std::mutex lock;
			static bool       tried = false;
			static auto&      device = *new Device;  // never destroyed: nothing may reach for the graphics card when the game ends
			const std::scoped_lock guard(lock);
			auto* const            renderer = RE::BSGraphics::Renderer::GetSingleton();
			if (!tried && renderer && renderer->GetRuntimeData().forwarder && renderer->GetRuntimeData().context) {
				tried = true;
				const auto  start = Clock::now();
				std::string error;
				device.gpu = Strands::Gpu::Create(reinterpret_cast<ID3D11Device*>(renderer->GetRuntimeData().forwarder), error);
				if (device.gpu) {
					device.context = reinterpret_cast<ID3D11DeviceContext*>(renderer->GetRuntimeData().context);
					device.timer = std::make_unique<Strands::GpuTimer>(device.gpu);
					logs::info("[TressFX] Ready on the graphics card ({:.0f} ms)", Milliseconds(start));
				} else {
					logs::error("[TressFX] The graphics card cannot do it: {}", error);
				}
			}
			return device.gpu ? &device : nullptr;
		}

		// The engine's own threads use the device's context under this.
		class RendererLock
		{
		public:
			RendererLock() { REX::W32::EnterCriticalSection(&lock_); }
			~RendererLock() { REX::W32::LeaveCriticalSection(&lock_); }
			RendererLock(const RendererLock&) = delete;
			RendererLock& operator=(const RendererLock&) = delete;

		private:
			REX::W32::CRITICAL_SECTION& lock_{ RE::BSGraphics::Renderer::GetSingleton()->GetLock() };
		};

		class Hash
		{
		public:
			explicit Hash(std::uint64_t a_from = 14695981039346656037ull) : value_(a_from) {}

			template <class T>
			void Add(std::span<const T> a_values)
			{
				static_assert(sizeof(T) % sizeof(std::uint32_t) == 0);
				Add(a_values.size());
				const auto* bytes = reinterpret_cast<const std::uint8_t*>(a_values.data());
				for (std::size_t i = 0; i < a_values.size_bytes(); i += sizeof(std::uint32_t)) {
					std::uint32_t word;
					std::memcpy(&word, bytes + i, sizeof(word));
					Add(word);
				}
			}
			void                        Add(std::uint64_t a_value) { value_ = (value_ ^ a_value) * 1099511628211ull; }
			[[nodiscard]] std::uint64_t Value() const { return value_; }

		private:
			std::uint64_t value_;
		};

		// What the strands come from.
		std::uint64_t StyleOf(const Look& a_look)
		{
			Hash hash;
			for (const auto& mesh : a_look.meshes) {
				hash.Add(std::span(std::as_const(mesh.rest)));
				hash.Add(std::span(std::as_const(mesh.texture)));
				hash.Add(std::span(std::as_const(mesh.triangles)));
				hash.Add(mesh.asset ? mesh.asset->cacheKey : 0);
				hash.Add(mesh.asset ? static_cast<std::uint64_t>(mesh.asset->regime) : 0);
			}
			hash.Add(std::span(&a_look.head.center, 1));
			hash.Add(std::span(&a_look.head.radii, 1));
			return hash.Value();
		}

		std::uint64_t FitOf(const Look& a_look, std::uint64_t a_style)
		{
			Hash hash(a_style);
			for (const auto& mesh : a_look.meshes) {
				hash.Add(std::span(std::as_const(mesh.fitted)));
				hash.Add(std::span(std::as_const(mesh.held)));
			}
			return hash.Value();
		}

		// The strands in a hair. Everyone who wears it shares them. In the background only.
		std::shared_ptr<const Strands::TracedHair> Trace(const Look& a_look, std::uint64_t a_style, std::uint32_t a_most)
		{
			struct Kept
			{
				std::uint64_t                              key;
				std::shared_ptr<const Strands::TracedHair> hair;
			};
			static auto& kept = *new std::vector<Kept>;  // the last one used at the end
			Hash         hash(a_style);
			hash.Add(std::uint64_t{ a_most });
			const auto key = hash.Value();
			if (const auto found = std::ranges::find(kept, key, &Kept::key); found != kept.end()) {
				std::rotate(found, found + 1, kept.end());
				return kept.back().hair;
			}
			const auto                      start = Clock::now();
			std::vector<Strands::TraceMesh> meshes;
			std::size_t                     vertices = 0, moving = 0, plain = 0;
			for (const auto& mesh : a_look.meshes) {
				meshes.push_back({ mesh.rest, mesh.texture, mesh.triangles, mesh.asset.get() });
				vertices += mesh.rest.size();
				plain += mesh.texture.empty();
			}
			auto hair = std::make_shared<const Strands::TracedHair>(Strands::TraceStrands(meshes, a_look.head, { .most = a_most }));
			for (const auto& moved : hair->moved) {
				moving += moved.size();
			}
			using Kind = Strands::StrandKind;
			const auto of = [&](Kind a_kind) { return hair->strands[static_cast<std::size_t>(a_kind)]; };
			logs::info(
				"[TressFX] '{}': {} strands of {} points in {} locks (long {}, short {}, stubs {}, bangs {}, crest {}, braids {}), {} grow out of others, {} freed, {} ties, {:.2f} units apart (at most {} strands); {} of {} vertices move{}; found in {:.0f} ms",
				a_look.name, hair->StrandCount(), hair->pointsPerStrand, hair->locks, of(Kind::kLong), of(Kind::kShort), of(Kind::kStub), of(Kind::kBangs), of(Kind::kCrest), of(Kind::kRope),
				hair->joined, hair->freed, hair->ties.size(), hair->apart, a_most, moving, vertices, plain ? std::format("; {} mesh(es) without readable texture coordinates", plain) : std::string{}, Milliseconds(start));
			if (kept.size() >= kMostTraces) {
				kept.erase(kept.begin());
			}
			kept.push_back({ key, hair });
			return hair;
		}

		struct Armor
		{
			std::vector<CharacterMesh::Bone> bones;
			std::unique_ptr<MeshCollider>    collider;  // null when there is nothing to keep out of
		};

		// The mod's settings, as numbers.
		struct Numbers
		{
			Strands::KindPhysics physics;
			Strands::Collision   collision;
			float                margin{ 0 };
			bool                 collides{ true };
			float                breeze{ 0 };
			std::uint32_t        strands{ 0 };
		};
	}

	struct Hair::State
	{
		Wearer                        wearer;
		RE::NiPointer<RE::NiAVObject> root;
		std::string                   who;
		RE::FormID                    owner{ 0 };

		std::shared_ptr<const Look> look;
		std::uint64_t               style{ 0 }, fit{ 0 };
		Numbers                     numbers;           // what is wanted,
		float                       steady{ kSteady };  // for so many seconds,
		Strands::Collision          madeWith;          // and what the strands were made with
		float                       madeMargin{ 0 };
		std::uint32_t               madeStrands{ 0 };

		std::shared_ptr<Later<std::unique_ptr<MovingHair>>> making;
		std::unique_ptr<MovingHair>                         hair;
		int                                                 restarts{ 0 };
		bool                                                failed{ false };

		std::shared_ptr<Later<std::unique_ptr<MeshCollider>>> sorting;
		Armor                                                 armor, next;  // next: its bones, while the collider is being made
		std::size_t                                           armorMeshes{ 0 };
		std::uint32_t                                         nextLook{ 0 };
		std::size_t                                           stamp{ 0 };
		bool                                                  dressed{ false };  // it is known what they wear

		RE::NiPoint3  anchor;
		std::uint32_t asked{ 0 };  // in this frame last
		std::uint32_t moved{ 0 };  // the same
		bool          wanted{ false };
		bool          admitted{ false };
		float         seconds{ 0 };
		float         distance{ 0 };
		float         pixel{ 0 };

		Strands::Playback playback;
		double            time{ 0 };
		float             share{ 0 };
		std::vector<Vec4> shown, written;

		void LetGo()
		{
			making.reset();
			hair.reset();
			playback.Clear();
			share = 0;
			moved = 0;
			written.clear();
		}

		void Fail(std::string_view a_why)
		{
			LetGo();
			failed = true;
			logs::error("[TressFX] {}: {}. This mod's own physics goes on", who, a_why);
		}
	};

	namespace
	{
		using State = Hair::State;

		std::vector<std::weak_ptr<State>>& All()
		{
			static auto& all = *new std::vector<std::weak_ptr<State>>;
			return all;
		}

		// What it holds belongs to the game's scene, so it goes on the main thread.
		struct Leaving
		{
			std::mutex                          lock;
			std::vector<std::shared_ptr<State>> states;
		};
		Leaving& GetLeaving()
		{
			static auto& leaving = *new Leaving;
			return leaving;
		}

		std::uint32_t frameNumber = 0;

		// Whose hair is kept out of armor here, as of the last frame that counted.
		struct Kept
		{
			std::mutex              lock;
			std::vector<RE::FormID> actors;
		};
		Kept& GetKept()
		{
			static auto& kept = *new Kept;
			return kept;
		}

		void TellWhoIsKept()
		{
			std::vector<RE::FormID> actors;
			for (const auto& entry : All()) {
				// Only once they have all of it: until then the guides move it as well.
				if (const auto state = entry.lock(); state && state->owner && state->hair && !state->failed && state->share >= 1 && state->numbers.collides && frameNumber - state->asked <= kGone) {
					actors.push_back(state->owner);
				}
			}
			auto&                  kept = GetKept();
			const std::scoped_lock guard(kept.lock);
			kept.actors.swap(actors);
		}
		double        runningTime = 0;  // for the wind

		// Whatever goes wrong with one head must not get out into the game, which would end there.
		template <class F>
		bool Guarded(State& a_state, F&& a_do)
		{
			try {
				return a_do();
			} catch (const GpuError& e) {
				a_state.Fail(std::format("no {} (error {:08X})", e.what, static_cast<std::uint32_t>(e.result)));
			} catch (const std::exception& e) {
				a_state.Fail(e.what());
			}
			return false;
		}

		// False while there are no strands.
		bool Prepare(State& a_state)
		{
			if (a_state.making && a_state.making->Done()) {
				const auto made = std::exchange(a_state.making, nullptr);
				if (!made->Error().empty()) {
					a_state.Fail(made->Error());
					return false;
				}
				a_state.hair = made->Take();
				a_state.playback.Clear();
				a_state.share = 0;
				a_state.moved = 0;
				a_state.written.clear();
				if (!a_state.hair) {
					a_state.failed = true;
					logs::info("[TressFX] {}: nothing in it hangs on strands. This mod's own physics goes on", a_state.who);
					return false;
				}
				a_state.hair->SetPhysics(a_state.numbers.physics);
			}
			const bool stale = a_state.hair && a_state.steady >= kSteady && (a_state.madeWith != a_state.numbers.collision || a_state.madeMargin != a_state.numbers.margin || a_state.madeStrands != a_state.numbers.strands);
			if (stale) {
				a_state.LetGo();
			}
			if (!a_state.hair && !a_state.making) {
				a_state.madeWith = a_state.numbers.collision;
				a_state.madeMargin = a_state.numbers.margin;
				a_state.madeStrands = a_state.numbers.strands;
				a_state.making = Later<std::unique_ptr<MovingHair>>::Make([gpu = GetDevice()->gpu, look = a_state.look, style = a_state.style, numbers = a_state.numbers]() -> std::unique_ptr<MovingHair> {
					auto traced = Trace(*look, style, numbers.strands);
					if (!traced->StrandCount() || !traced->moving) {
						return nullptr;
					}
					std::vector<MovingHair::Resting> meshes;
					for (const auto& mesh : look->meshes) {
						const bool fitted = mesh.fitted.size() == mesh.rest.size() && mesh.held.size() == mesh.rest.size();
						meshes.push_back(fitted ? MovingHair::Resting{ mesh.fitted, mesh.held } : MovingHair::Resting{ mesh.rest, {} });
					}
					return std::make_unique<MovingHair>(gpu, std::move(traced), meshes, numbers.physics, numbers.collision, numbers.margin);
				});
			}
			return a_state.hair != nullptr;
		}

		void LookAtArmor(State& a_state)
		{
			if (a_state.sorting && a_state.sorting->Done()) {
				const auto sorted = std::exchange(a_state.sorting, nullptr);
				if (!sorted->Error().empty()) {
					a_state.Fail(sorted->Error());
					return;
				}
				a_state.armor = { std::move(a_state.next.bones), sorted->Take() };
				if (std::exchange(a_state.dressed, true) && a_state.hair) {
					a_state.hair->Strands().Rouse();
				}
				logs::info("[TressFX] {}: keeps out of {} meshes, {} triangles", a_state.who, a_state.armorMeshes, a_state.armor.collider ? a_state.armor.collider->TriangleCount() : 0);
			}
			if (a_state.sorting || frameNumber < a_state.nextLook) {
				return;
			}
			a_state.nextLook = frameNumber + kLookEvery;
			auto&       root = *a_state.root;
			const auto& head = *a_state.wearer.head;
			const auto  leftOut = FindLeftOut(*a_state.wearer.hair, a_state.wearer.meshes);
			const auto  stamp = CharacterStamp(root, head, leftOut);
			if (stamp == a_state.stamp) {
				return;
			}
			a_state.stamp = stamp;
			auto character = CopyCharacter(root, head, leftOut);
			// Which way is up matters to it, so it gets the character standing, whatever way they face or lie.
			const auto        origin = head.world.translate;
			const Mat4        upright = ToMatrix(root.world, origin).AffineInverse();
			std::vector<Mat4> pose;
			pose.reserve(character.bones.size());
			for (const auto& bone : character.bones) {
				pose.push_back(bone.object ? bone.skinToBone * ToMatrix(bone.object->world, origin) * upright : Mat4{});
			}
			// The bones stay here: they are the game's, and no other thread may be the last to let go of one.
			a_state.next.bones = std::move(character.bones);
			a_state.armorMeshes = character.meshes.size();
			a_state.sorting = Later<std::unique_ptr<MeshCollider>>::Make([gpu = GetDevice()->gpu, space = a_state.hair->Strands().Model().Space(Strands::CellsFor(a_state.pixel)), meshes = std::move(character.meshes), pose = std::move(pose)]() -> std::unique_ptr<MeshCollider> {
				const auto outer = Strands::OuterSurface(meshes, pose);
				if (std::ranges::none_of(outer, [](const Strands::ColliderMesh& a_mesh) { return !a_mesh.triangles.empty(); })) {
					return nullptr;
				}
				auto collider = std::make_unique<MeshCollider>(gpu, outer);
				collider->SetVolume(space);
				return collider;
			});
		}

		bool InPlace(std::span<const Vec4> a_places)
		{
			return std::ranges::all_of(a_places, [](const Vec4& a_at) { return std::abs(a_at.x) < kFarthest && std::abs(a_at.y) < kFarthest && std::abs(a_at.z) < kFarthest; });
		}

		// False while nothing has come back from the graphics card.
		bool ReadBack(State& a_state)
		{
			{
				const RendererLock lock;
				double             time = 0;
				auto               places = a_state.playback.Spare();
				while (a_state.hair->Meshes().Read(GetDevice()->context, places, time)) {
					if (!InPlace(places)) {
						if (++a_state.restarts > kMostRestarts) {
							a_state.Fail("its strands do not stay on the head");
						} else {
							logs::warn("[TressFX] {}: its strands came off the head; they start anew", a_state.who);
							a_state.LetGo();
						}
						return false;
					}
					a_state.playback.Add(time, std::move(places));
					places = a_state.playback.Spare();
				}
			}
			return a_state.playback.Show(a_state.time, a_state.shown);
		}

		// The nearest get strands. A little is added for those that had none, so two at the limit do not take turns.
		void Admit()
		{
			std::vector<std::pair<float, std::shared_ptr<State>>> others;
			for (const auto& entry : All()) {
				auto state = entry.lock();
				if (!state) {
					continue;
				}
				const bool gone = !state->asked || frameNumber - state->asked > kForgotten;
				if (state->wearer.player) {
					state->admitted = true;
				} else if (gone) {
					state->admitted = false;
				} else {
					others.emplace_back(state->distance * (state->admitted ? 1.0f : kAsBefore), std::move(state));
					continue;
				}
				if (!state->admitted) {
					state->LetGo();
				}
			}
			std::ranges::sort(others, {}, [](const auto& a_other) { return a_other.first; });
			for (std::size_t i = 0; i < others.size(); ++i) {
				auto& state = *others[i].second;
				state.admitted = i < kMostOthers;
				if (!state.admitted) {
					state.LetGo();
				}
			}
		}

		Vec3 Wind()
		{
			const auto* sky = RE::Sky::GetSingleton();
			if (!sky || sky->mode.get() != RE::Sky::Mode::kFull || !std::isfinite(sky->windSpeed) || !std::isfinite(sky->windAngle)) {
				return {};
			}
			const float speed = std::clamp(sky->windSpeed, 0.0f, 1.0f) * kFullWind;
			return { std::sin(sky->windAngle) * speed, std::cos(sky->windAngle) * speed, 0 };
		}

		// False when there is no head there.
		bool Begin(State& a_state, const Vec3& a_wind)
		{
			auto& strands = a_state.hair->Strands();
			auto& world = a_state.wearer.head->world;
			if (a_state.moved && world.translate.GetDistance(a_state.anchor) > kAnchorReach) {
				strands.MoveOrigin(Relative(world.translate, a_state.anchor));
				a_state.anchor = world.translate;
			} else if (!a_state.moved) {
				a_state.anchor = world.translate;
			}
			StrandInstance::Frame frame;
			frame.cut = a_state.moved && frameNumber - a_state.moved > kGone;
			frame.seconds = a_state.seconds;
			frame.time = static_cast<float>(std::fmod(runningTime, 3600.0));
			// The breeze comes from all sides in turn, so that nothing leans one way for long.
			frame.wind = a_wind + Vec3{ std::sin(frame.time * 0.31f), std::cos(frame.time * 0.31f), 0 } * a_state.numbers.breeze;
			frame.step = Strands::StepFor(a_state.pixel);
			frame.head = ToPose(world, a_state.anchor);
			frame.body = a_state.wearer.chest ? ToPose(a_state.wearer.chest->world, a_state.anchor) : frame.head;
			if (!strands.BeginFrame(frame)) {
				return false;
			}
			a_state.moved = frameNumber;
			return true;
		}

		Mat4 BoneToWorld(const State& a_state, const CharacterMesh::Bone& a_bone)
		{
			if (!a_bone.object) {
				return {};
			}
			Mat4 out = a_bone.skinToBone * ToMatrix(a_bone.object->world, a_state.anchor);
			if (a_bone.attached) {
				const RE::NiAVObject* at = a_bone.object.get();
				while (at && at != a_state.root.get()) {
					at = at->parent;
				}
				if (!at) {  // taken off: out of the way until the collider is made anew
					out.m[3][2] -= 10000;
				}
			}
			return out;
		}

		void Simulate(std::span<const std::shared_ptr<State>> a_all)
		{
			std::vector<std::vector<Mat4>>    bones(a_all.size());
			std::vector<MeshCollider::Posed>  bodies;
			std::vector<StrandInstance::Task> tasks;
			for (std::size_t i = 0; i < a_all.size(); ++i) {
				auto&      state = *a_all[i];
				auto&      strands = state.hair->Strands();
				auto*      collider = state.numbers.collides ? state.armor.collider.get() : nullptr;
				const auto toSim = strands.WorldToSim();
				if (collider) {
					collider->SetVolume(strands.Model().Space(Strands::CellsFor(state.pixel)));
					for (const auto& bone : state.armor.bones) {
						bones[i].push_back(BoneToWorld(state, bone) * toSim);
					}
					bodies.push_back({ collider, bones[i], strands.Stands() });
				}
				tasks.push_back({ &strands, collider, kSettling });
			}

			const auto&                 device = *GetDevice();
			const RendererLock          lock;
			auto* const                 context = device.context;
			const Strands::ComputeState before(context);
			device.timer->Begin(context);
			if (!bodies.empty()) {
				MeshCollider::Update(context, bodies);
			}
			StrandInstance::Simulate(context, tasks);
			for (std::size_t i = 0; i < a_all.size(); ++i) {
				a_all[i]->hair->Meshes().Skin(context, a_all[i]->hair->Strands(), tasks[i].collider, tasks[i].restarted, a_all[i]->time);
			}
			device.timer->End(context);
		}
	}

	Availability GetAvailability()
	{
		if (!StrandHairCompat::IsInstalled()) {
			return Availability::kNoStrandHair;
		}
		return GetDevice() ? Availability::kAvailable : Availability::kNoGraphics;
	}

	bool IsActive()
	{
		if (Settings::GetPhysicsMode() != Settings::PhysicsMode::kTressFx) {
			return false;
		}
		const auto  availability = GetAvailability();
		static auto s_told = std::optional<Availability>{};
		if (s_told != availability) {
			s_told = availability;
			switch (availability) {
			case Availability::kAvailable:
				logs::info("[TressFX] AMD TressFX physics moves the hair, on the graphics card.");
				break;
			case Availability::kNoStrandHair:
				logs::warn("sPhysicsMode is TressFX, but the mod it needs, StrandHair - TressFX Hair Engine, is not installed: using SMP like physics.");
				break;
			case Availability::kNoGraphics:
				logs::warn("sPhysicsMode is TressFX, but this graphics card cannot do it: using SMP like physics.");
				break;
			}
		}
		return availability == Availability::kAvailable;
	}

	double GraphicsTime()
	{
		const auto* device = GetDevice();
		return device ? device->timer->Milliseconds() : 0;
	}

	void RunFrame(bool a_paused)
	{
		{
			auto&                               leaving = GetLeaving();
			std::vector<std::shared_ptr<State>> gone;
			{
				const std::scoped_lock guard(leaving.lock);
				gone.swap(leaving.states);
			}
		}
		if (!Settings::IsEnabled() || All().empty()) {
			auto&                  kept = GetKept();
			const std::scoped_lock guard(kept.lock);
			kept.actors.clear();
		}
		if (a_paused || All().empty()) {
			return;  // frames in which the game stands still do not count: hair swings on after them
		}
		++frameNumber;
		std::erase_if(All(), [](const auto& a_state) { return a_state.expired(); });
		if (frameNumber % kLookEvery == 0) {
			Admit();
		}
		TellWhoIsKept();

		std::vector<std::shared_ptr<State>> now;
		float                               seconds = 0;
		for (const auto& entry : All()) {
			if (auto state = entry.lock(); state && std::exchange(state->wanted, false) && state->hair) {
				seconds = (std::max)(seconds, state->seconds);
				now.push_back(std::move(state));
			}
		}
		runningTime += seconds;
		const Vec3 wind = Wind();
		std::erase_if(now, [&](const auto& a_state) { return !Guarded(*a_state, [&] { return Begin(*a_state, wind); }); });
		if (now.empty()) {
			return;
		}
		const auto fail = [&](std::string_view a_why) {
			for (const auto& state : now) {
				state->Fail(a_why);
			}
		};
		try {
			Simulate(now);
			static std::uint32_t ran = 0;
			if (++ran % kTellEvery == kTellEvery / 12) {
				logs::info("[TressFX] {:.2f} ms a frame on the graphics card for {} head(s) of hair", GraphicsTime(), now.size());
			}
		} catch (const GpuError& e) {
			fail(std::format("no {} (error {:08X})", e.what, static_cast<std::uint32_t>(e.result)));
		} catch (const std::exception& e) {
			fail(e.what());
		}
	}

	bool KeepsOutOfArmor(RE::FormID a_actor)
	{
		auto&                  kept = GetKept();
		const std::scoped_lock guard(kept.lock);
		return std::ranges::contains(kept.actors, a_actor);
	}

	Hair& Hair::operator=(Hair&& a_other) noexcept
	{
		if (this != &a_other) {
			Stop();
			_state = std::move(a_other._state);
		}
		return *this;
	}

	void Hair::Wear(Wearer a_wearer, Look a_look)
	{
		if (!a_wearer.hair || !a_wearer.head) {
			Stop();
			return;
		}
		const auto style = StyleOf(a_look), fit = FitOf(a_look, style);
		if (!_state || _state->wearer.hair != a_wearer.hair || _state->wearer.head != a_wearer.head) {
			// The skeleton is the nearest fading node above.
			RE::NiAVObject* root = nullptr;
			for (RE::NiAVObject* at = a_wearer.hair->parent; at; at = at->parent) {
				root = at;
				if (at->AsFadeNode()) {
					break;
				}
			}
			Stop();
			if (!root) {
				return;
			}
			_state = std::make_shared<State>();
			_state->root.reset(root);
			_state->admitted = a_wearer.player;
			auto*       owner = a_wearer.hair->GetUserData();
			const auto* name = owner ? owner->GetDisplayFullName() : nullptr;
			_state->owner = owner ? owner->GetFormID() : 0;
			_state->who = std::format("'{}' on {}", a_look.name, name ? name : "someone");
			All().push_back(_state);
		}
		_state->wearer = std::move(a_wearer);
		if (_state->fit == fit && _state->look) {
			return;
		}
		_state->LetGo();
		_state->style = style;
		_state->fit = fit;
		_state->look = std::make_shared<const Look>(std::move(a_look));
		_state->failed = false;
		_state->restarts = 0;
	}

	std::optional<Placed> Hair::Step(const Motion& a_motion)
	{
		if (!_state || !_state->look || _state->failed || !GetDevice()) {
			return std::nullopt;
		}
		auto& state = *_state;
		state.asked = (std::max)(frameNumber, 1u);
		state.distance = a_motion.distance;
		state.seconds = std::isfinite(a_motion.seconds) ? std::clamp(a_motion.seconds, 0.0f, 0.25f) : 0.0f;
		if (const float pixel = a_motion.distance * kPixel; pixel > state.pixel * kAsBefore || pixel < state.pixel / kAsBefore) {
			state.pixel = pixel;
		}
		if (!state.admitted) {
			return std::nullopt;
		}

		const Numbers numbers{ PhysicsForAll(a_motion.settings, a_motion.shortMoves), CollisionFor(a_motion.settings), MeshMarginFor(a_motion.settings), a_motion.settings.enableCollisions, BreezeFor(a_motion.settings), a_motion.settings.strands };
		const bool    others = numbers.collision != state.numbers.collision || numbers.margin != state.numbers.margin || numbers.strands != state.numbers.strands;
		const bool    physics = numbers.physics != state.numbers.physics;
		state.steady = others ? 0.0f : state.steady + state.seconds;
		state.numbers = numbers;

		const bool shows = Guarded(state, [&] {
			if (!Prepare(state)) {
				return false;
			}
			if (physics) {
				state.hair->SetPhysics(numbers.physics);
			}
			if (numbers.collides) {
				LookAtArmor(state);
				if (state.failed || !state.dressed) {
					return false;
				}
			}
			state.time += state.seconds;
			state.wanted = true;
			// At first they settle on what the character wears.
			return ReadBack(state) && (state.share > 0 || state.hair->Strands().Ready());
		});
		if (!shows) {
			return std::nullopt;
		}
		if (state.share < 1) {
			state.share = (std::min)(state.share + state.seconds / kFade, 1.0f);
			if (state.share >= 1) {
				logs::info("[TressFX] {}: {} strands move it, shown {:.0f} ms after they were asked to", state.who, state.hair->Traced().StrandCount(), state.playback.Late() * 1000);
			}
		}
		float change = 0;
		if (state.written.size() != state.shown.size()) {
			change = (std::numeric_limits<float>::max)();
		} else {
			for (std::size_t i = 0; i < state.shown.size(); ++i) {
				const auto &a = state.shown[i], &b = state.written[i];
				change = (std::max)(change, (a.x - b.x) * (a.x - b.x) + (a.y - b.y) * (a.y - b.y) + (a.z - b.z) * (a.z - b.z));
			}
			change = std::sqrt(change);
		}
		// Slowly at first and at last.
		return Placed{ &state.hair->Traced(), state.shown, state.share * state.share * (3 - 2 * state.share), change };
	}

	void Hair::Written(bool a_is)
	{
		if (_state) {
			if (a_is) {
				_state->written = _state->shown;
			} else {
				_state->written.clear();
			}
		}
	}

	void Hair::Restart()
	{
		if (_state) {
			_state->LetGo();
			_state->failed = false;
			_state->restarts = 0;
		}
	}

	void Hair::Stop()
	{
		if (_state) {
			auto&                  leaving = GetLeaving();
			const std::scoped_lock guard(leaving.lock);
			leaving.states.push_back(std::move(_state));
			_state.reset();
		}
	}
}
