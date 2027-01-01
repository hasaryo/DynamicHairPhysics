#include "StrandInstance.h"

#include "SdfConstants.h"

#include <bit>
#include <limits>
#include <numbers>

namespace DynamicHairPhysics::Strands
{
	namespace
	{
		constexpr float         kStep = 1.0f / 120.0f;
		constexpr int           kCutSteps = 4;                 // gets hair out of what the body does by now
		constexpr float         kLongestFrame = 1.0f / 15.0f;  // slower than this, hair runs in slow motion
		constexpr float         kTeleport = 200.0f;            // units in one frame: no one moves that fast
		constexpr float         kAboutFace = 1.8f;             // radians in one frame: nor turns
		constexpr float         kStirs = 1e-3f;                // units or radians: less is no motion
		constexpr Vec3          kScalpCenter{ 0, 1.8f, 2.4f };
		constexpr std::uint32_t kMaxBones = 16;
		// What counts as moving about, for hair that rests on something. See Settle() in the collision shader.
		constexpr float kLever = 10;          // units
		constexpr float kBusyTurn = 25;       // units/s
		constexpr float kBusyJolt = 500;      // units/s^2
		constexpr float kJoltTime = 0.06f;    // seconds
		constexpr float kBusyWind = 1200;     // units/s^2
		constexpr float kIdle = 0.1f;         // breathing
		constexpr float kCalmDown = 0.6f;    // seconds
		constexpr float kLiftTime = 0.02f;   // seconds: smooths how the head is lifted and dropped
		constexpr float kStillAir = 0.8f;    // of the air goes up and down with the character: a jump is no storm
		constexpr float kBlow = 6;           // units of gravity
		constexpr float kLiftShare = 0.6f;   // of a lift is taken on; the rest presses hair down for a moment
		// How far forward of where it was combed hair may be before it is drawn back, in units.
		constexpr float kMayFall = 1.5f;
		constexpr float kFarthest = 6;
		constexpr float kBowed = 0.6f;       // radians: beside the face hair feels no more of a bowed head than that
		constexpr Vec3  kBackToHead{ 0, 4.36f, 29.1f };  // from the upper back to the head of someone who stands straight

		struct SimConstants  // tressfxSimParameters
		{
			Vec4         wind[4];
			Vec4         shape;           // damping, local stiffness, global stiffness, global range
			Vec4         gravityTimeTip;  // unused, time step, tip separation, frizz
			std::int32_t simInts[4];      // length iterations, local iterations, follow strands to place, guides per bundle
			std::int32_t counts[4];       // strands per thread group, follow per guide, vertices per strand
			Vec4         shock;           // amount, step over 1/120 s, whether the strands' frames turn with the head too
			float        reset;
			float        clampDelta;
			float        stepRatio;
			float        bundleHold;
			Vec4         gravity;      // acceleration, style hold
			Vec4         originShift;
			Mat4         headStep;
			Mat4         upright;
			Vec4         keepOffFace;     // share of a step, how far forward hair may swing first, the most that counts; how far strands go back to each other in a step
			Vec4         kick;            // how far a sudden change of speed takes hair in a step like the last
			Vec4         carried;         // how far a step takes hair that goes up and down with the head
			Vec4         risen;           // how far the head went up in this step, as much of it as moves hair directly on top of shock
			Vec4         besideFace;      // gravity as hair beside the face feels it
			Mat4         bones[kMaxBones];
		};
		static_assert(sizeof(SimConstants) == 400 + 64 * kMaxBones);

		Vec4 Pad(const Vec3& v, float w = 0) { return { v.x, v.y, v.z, w }; }

		// What every pass over a part's strands has to know about them.
		SimConstants Strands(std::uint32_t a_vertsPerStrand)
		{
			SimConstants out{};
			out.counts[0] = static_cast<int>(64 / a_vertsPerStrand);
			out.counts[2] = static_cast<int>(a_vertsPerStrand);
			return out;
		}

		// How far back to its place a point goes in a step a_longer times as long as the one a_pull is for. In a step, a force moves it by
		// the square of the time, so to hang as low and swing as fast as it did, it has to be pulled that much harder.
		float PullFor(float a_pull, float a_longer)
		{
			const float square = a_longer * a_longer;
			return a_pull * square / (1 + a_pull * (square - 1));
		}

		float Angle(const Quat& a, const Quat& b)
		{
			// By the difference, not the cosine: that cannot tell small angles from none.
			const float sign = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w < 0 ? -1.0f : 1.0f;
			const float x = a.x - sign * b.x, y = a.y - sign * b.y, z = a.z - sign * b.z, w = a.w - sign * b.w;
			return 4 * std::asin((std::min)(std::sqrt(x * x + y * y + z * z + w * w) / 2, 1.0f));
		}

		// Turns directions of a straight standing head into those of one that is on this back and looks this way. Without the
		// nodding: hair on the back does not come along when the chin goes down.
		Mat4 Upright(const Pose& a_head, const Pose& a_body)
		{
			const auto axes = [](Vec3 a_up, const Vec3& a_front) {
				a_up = Normalize(a_up);
				const Vec3 front = Normalize(a_front - a_up * Dot(a_front, a_up));
				const Vec3 right = Cross(front, a_up);
				Mat4       out;
				const Vec3 rows[3]{ right, front, a_up };
				for (int i = 0; i < 3; ++i) {
					out.m[i][0] = rows[i].x;
					out.m[i][1] = rows[i].y;
					out.m[i][2] = rows[i].z;
				}
				return out;
			};
			const Vec3 front = a_head.rotation.Rotate({ 0, 1, 0 });
			const Vec3 up = a_head.position - a_body.position;
			const Pose straight{ a_head.rotation, {}, 1 };
			// No back to go by, or a head that looks along it: the head it is.
			if (Length(up) < 1e-3f || std::abs(Dot(Normalize(up), front)) > 0.95f) {
				return Mat4::From(straight);
			}
			return axes(kBackToHead, { 0, 1, 0 }).AffineInverse() * axes(up, front);
		}

		// How much of a sudden change of the head's speed hair takes on for good, over what it takes on of all motion (shock):
		// all of it when the head is thrown about, so that nothing tears and a jump does not leave the hair behind.
		float Suddenness(const Physics& a_physics, float a_jolt)
		{
			return std::clamp(a_jolt / (std::max)(a_physics.shockLimit, 1.0f) - 1, 0.0f, 1.0f);
		}

		Vec3 Up(const Vec3& a_gravity)
		{
			const float weight = Length(a_gravity);
			return weight > 1e-3f ? a_gravity / -weight : Vec3{};
		}

		// The part of the head's speed a strand can have itself.
		Vec3 Own(const Physics& a_physics, const Vec3& a_speed, const Vec3& a_up)
		{
			const float length = Length(a_speed);
			const Vec3  own = length > a_physics.maxSpeed ? a_speed * (a_physics.maxSpeed / length) : a_speed;
			return own - a_up * (Dot(own, a_up) * (1 - a_physics.bounce));
		}

		// How much of the head's motion moves hair directly. What is faster than a strand can be does so whole.
		float Carried(const Physics& a_physics, const Vec3& a_speed)
		{
			const float length = Length(a_speed);
			return 1 - (1 - a_physics.shock) * (length > a_physics.maxSpeed ? a_physics.maxSpeed / length : 1.0f);
		}

		// What holds a style up holds it to the head. When the head drops there is less to hold, and in a fall nothing: hair comes
		// down with it instead of floating up. a_lift: how hard the head is lifted, in units of gravity.
		float Support(const Physics& a_physics, float a_lift)
		{
			const float lift = std::clamp(a_lift, -1.0f, 1.0f) * (a_lift > 0 ? kLiftShare : 1.0f);
			return (std::max)(1 + (1 - a_physics.shock) * a_physics.bounce * lift / (std::max)(a_physics.weight * a_physics.styleHold, 0.1f), 0.0f);
		}

		// How far a head looks down, in radians. Below 0 it looks up.
		float Bow(const Vec3& a_gravity, const Quat& a_head)
		{
			return std::atan2(Dot(a_gravity, a_head.Rotate({ 0, 1, 0 })), -Dot(a_gravity, a_head.Rotate({ 0, 0, 1 })));
		}

		// Gravity as hair beside the face feels it. Of someone who looks down at their work the whole head of hair would hang before the
		// face, as it does. No one in Skyrim is used to that, so less and less of the bow counts the deeper it is. A head that is tilted
		// back or to the side is felt whole.
		Vec3 BesideFace(const Vec3& a_gravity, const Quat& a_head, float a_much)
		{
			const Vec3  up = a_head.Rotate({ 0, 0, 1 }), front = a_head.Rotate({ 0, 1, 0 });
			const float down = -Dot(a_gravity, up), ahead = Dot(a_gravity, front);
			const float bow = Bow(a_gravity, a_head);
			if (bow <= 0 || a_much <= 0) {
				return a_gravity;
			}
			const float felt = std::lerp(bow, kBowed * (1 - std::exp(-bow / kBowed)), a_much);
			const float strength = std::sqrt(down * down + ahead * ahead);
			return a_gravity + front * (strength * std::sin(felt) - ahead) - up * (strength * std::cos(felt) - down);
		}

		// TressFX blends four winds across the strands so they do not all move alike.
		void FillWind(SimConstants& a_out, const Vec3& a_wind, float a_time, float a_segmentLength)
		{
			const float strength = Length(a_wind);
			if (strength < 1e-3f) {
				return;
			}
			const Vec3  direction = a_wind / strength;
			const Vec3  across = Normalize(Cross(direction, std::abs(direction.z) < 0.9f ? Vec3{ 0, 0, 1 } : Vec3{ 1, 0, 0 }));
			const Vec3  other = Cross(direction, across);
			const float gust = 0.55f + 0.3f * std::sin(a_time * 1.7f) + 0.15f * std::sin(a_time * 4.3f + 1.0f);
			// The shader multiplies by the segment's length squared; taken out here so strand resolution does not matter.
			const float  scale = strength * gust / (a_segmentLength * a_segmentLength);
			const float  wobble = 0.35f;
			const Vec3   winds[4]{ direction + across * wobble, direction - across * wobble, direction + other * wobble, direction - other * wobble };
			for (int i = 0; i < 4; ++i) {
				a_out.wind[i] = Pad(winds[i] * (scale * 0.5f), a_time);
			}
		}
	}

	StrandInstance::StrandInstance(std::shared_ptr<const Gpu> a_gpu, std::shared_ptr<const StrandModel> a_model) :
		gpu_(std::move(a_gpu)), model_(std::move(a_model))
	{
		for (const auto& model : model_->parts) {
			const std::uint32_t strands = model.paddedStrands, points = strands * model_->vertsPerStrand;
			Part                part;
			part.positions = gpu_->Structured(sizeof(Vec4), points, nullptr, true);
			part.margins = gpu_->Structured(sizeof(float), points, nullptr, true);
			part.previous = gpu_->Structured(sizeof(Vec4), points, nullptr, true);
			part.frames = gpu_->Structured(sizeof(Vec4), points, nullptr, true);
			part.settling = gpu_->Structured(sizeof(Vec4) * 3, points, nullptr, true);
			part.pulls = gpu_->Structured(sizeof(Vec4) * 2, points, nullptr, true);
			part.strandLevel = gpu_->Structured(sizeof(Vec4) * 3, strands, nullptr, true);
			part.visible = gpu_->Structured(sizeof(float), strands, nullptr, true);
			part.sim = gpu_->Constants(sizeof(SimConstants));
			part.sdf = gpu_->Constants(sizeof(SdfConstants));
			parts_.push_back(std::move(part));
		}
	}

	bool StrandInstance::BeginFrame(const Frame& a_frame)
	{
		const auto usable = [](const Pose& a_pose) {
			return std::isfinite(Length(a_pose.position)) && std::isfinite(Dot(Vec3{ a_pose.rotation.x, a_pose.rotation.y, a_pose.rotation.z }, { 1, 1, 1 }) + a_pose.rotation.w) && a_pose.scale > 0.01f;
		};
		if (!usable(a_frame.head) || !usable(a_frame.body)) {
			return false;
		}
		const bool timeless = !(a_frame.seconds > 1e-5f);
		resetting_ = resetting_ || a_frame.reset;
		// There is nothing to be learned from how the head got here when no one saw it, when it is somewhere else altogether, or
		// when the game stands still and a menu turns the character or moves the body under the hair.
		const float way = Length(a_frame.head.position - frame_.head.position);
		const float turn = Angle(a_frame.head.rotation, frame_.head.rotation);
		const bool  stirs = way > kStirs || turn > kStirs || Length(a_frame.body.position - frame_.body.position) > kStirs || Angle(a_frame.body.rotation, frame_.body.rotation) > kStirs;
		adaptLeft_ = timeless ? adaptLeft_ : 0;  // when time goes on, hair gets out of new clothes by itself
		along_ = resetting_ || settleLeft_ > 0 || a_frame.cut || way > kTeleport || turn > kAboutFace || (timeless && (stirs || adaptLeft_ > 0));
		waits_ = timeless && !along_;
		lastHead_ = frame_.head;
		Pose lastBody = frame_.body;
		if (along_) {
			lastHead_ = { resetting_ ? a_frame.head.rotation : frame_.head.rotation, a_frame.head.position, a_frame.head.scale };
			lastBody = a_frame.body;
		}
		const auto unscaled = [&](Pose a_pose) {
			a_pose.position = (a_pose.position - a_frame.head.position) / a_frame.head.scale;
			a_pose.scale = 1;
			return Mat4::From(a_pose);
		};
		bodyBack_ = unscaled(a_frame.body).AffineInverse() * unscaled(lastBody);

		if (along_) {
			headSpeed_ = lastSpeed_ = usualSpeed_ = {};
			jolt_ = lift_ = 0;
			activity_ = 1;
			speedKnown_ = false;
		} else if (!timeless) {
			const Vec3 speed = (a_frame.head.position - lastHead_.position) / a_frame.seconds;
			lastSpeed_ = headSpeed_;
			headSpeed_ = speed;
			if (std::exchange(speedKnown_, true)) {
				jolt_ = Length(speed - lastSpeed_) / a_frame.seconds;
				if (const float gravity = Length(a_frame.gravity); gravity < 1e-3f) {
					lift_ = 0;
				} else {
					const float lift = -Dot(speed - lastSpeed_, a_frame.gravity) / (gravity * gravity * a_frame.seconds);
					// A blow is no lift: Suddenness() sees to those.
					lift_ += ((std::abs(lift) < kBlow ? std::clamp(lift, -1.0f, 1.0f) : 0.0f) - lift_) * (1 - std::exp(-a_frame.seconds / kLiftTime));
				}
			} else {
				jolt_ = std::numeric_limits<float>::infinity();  // hair that has no speed yet gets all of it
				usualSpeed_ = speed;
			}
			// How fast head and shoulders turn, together and against each other, and how hard the character is moved.
			const Vec3  at{ 0, 0, -kLever };
			const Mat4  headBack = unscaled(a_frame.head).AffineInverse() * unscaled(lastHead_);
			const float turning = (Length(headBack.Apply(at) - bodyBack_.Apply(at)) + kLever * (turn + Angle(a_frame.body.rotation, lastBody.rotation)) / 2) / a_frame.seconds;
			// Over a few frames: from one to the next, animations are too uneven to judge by.
			usualSpeed_ = speed + (usualSpeed_ - speed) * std::exp(-a_frame.seconds / kJoltTime);
			const float jolt = Length(speed - usualSpeed_) / kJoltTime;
			const float now = std::clamp(turning / kBusyTurn + jolt / kBusyJolt + Length(a_frame.wind) / kBusyWind - kIdle, 0.0f, 1.0f);
			activity_ = (std::max)(now, activity_ * std::exp(-a_frame.seconds / kCalmDown));
		}
		frame_ = a_frame;
		upright_ = Upright(a_frame.head, a_frame.body);
		// Who bends down far has it hang down past the face, like anyone.
		const float weight = Length(a_frame.gravity);
		const float standing = weight > 1e-3f ? -Dot({ upright_.m[2][0], upright_.m[2][1], upright_.m[2][2] }, a_frame.gravity) / weight : 1.0f;
		offFace_ = std::clamp((standing - 0.45f) / 0.3f, 0.0f, 1.0f);
		return true;
	}

	void StrandInstance::Rouse()
	{
		activity_ = 1;
		adaptLeft_ = kSettleSteps;
	}

	void StrandInstance::MoveOrigin(const Vec3& a_by)
	{
		frame_.head.position -= a_by;
		frame_.body.position -= a_by;
	}

	Mat4 StrandInstance::WorldToSim() const
	{
		Mat4        out;
		const float inverse = 1.0f / frame_.head.scale;
		out.m[0][0] = out.m[1][1] = out.m[2][2] = inverse;
		const Vec3 origin = frame_.head.position * -inverse;
		out.m[3][0] = origin.x;
		out.m[3][1] = origin.y;
		out.m[3][2] = origin.z;
		return out;
	}

	Pose StrandInstance::Chest() const
	{
		return { frame_.body.rotation, (frame_.body.position - frame_.head.position) / frame_.head.scale, 1 };
	}

	std::vector<StrandInstance::Step> StrandInstance::Steps(const MeshCollider* a_collider, int a_most, int& a_done)
	{
		std::vector<Step> out;
		if (along_) {
			const bool starts = resetting_ || settleLeft_ > 0;
			if (resetting_) {
				// A step of no time puts the hair in its authored pose, where the distances it keeps are measured.
				out.push_back({ .along = true, .reset = true });
				resetting_ = false;
				settleLeft_ = kSettleSteps;
			}
			// Then let it settle on armor the author never saw. Not less than a step: it has to keep up with the head.
			if (!a_collider && starts) {
				settleLeft_ = 0;
			}
			a_done = starts ? std::clamp(settleLeft_, 0, (std::max)(a_most, 1)) : a_collider ? kCutSteps : 1;
			const bool falls = starts || adaptLeft_ > 0;
			for (int i = 0; i < a_done; ++i) {
				out.push_back({ .seconds = frame_.seconds > 1e-5f || falls ? kStep : 0.0f, .from = i == 0 ? 0.0f : 1.0f, .first = i == 0, .along = true, .forget = i == 0 && !falls, .length = kStep });
			}
			if (!out.empty()) {
				out.back().arrives = true;
			} else {
				lastHead_ = frame_.head;
			}
			settleLeft_ = starts ? settleLeft_ - a_done : 0;
			adaptLeft_ = (std::max)(adaptLeft_ - a_done, 0);
			if (settleLeft_ > 0) {
				return out;
			}
		}
		const float seconds = std::clamp(frame_.seconds, 0.0f, kLongestFrame);
		if (seconds > 1e-5f) {
			const int   steps = std::clamp(static_cast<int>(std::lround(seconds / frame_.step)), 1, 8);
			const float share = 1.0f / static_cast<float>(steps), step = seconds * share;
			for (int i = 0; i < steps; ++i) {
				const float to = static_cast<float>(i + 1) / static_cast<float>(steps);
				out.push_back({ .seconds = step, .from = i == 0 ? 0.0f : to - share, .to = to, .first = i == 0, .share = share, .length = step });
			}
		}
		return out;
	}

	void StrandInstance::Simulate(ID3D11DeviceContext* a_context, std::span<Task> a_tasks)
	{
		struct Work
		{
			StrandInstance*     hair;
			const MeshCollider* collider;
			std::vector<Step>   steps;
		};
		std::vector<Work> all;
		std::size_t       longest = 0;
		for (auto& task : a_tasks) {
			Work work{ task.hair, task.collider, {} };
			task.restarted = task.hair->resetting_;
			work.steps = task.hair->Steps(work.collider, task.most, task.done);
			longest = (std::max)(longest, work.steps.size());
			all.push_back(std::move(work));
		}

		// Hairs, and the parts of one, know nothing of each other, so the card can work on all of them at once. That it does when none
		// of them waits for what was asked just before: every pass is asked for all parts of all hairs, and only then the next.
		// And no buffer of theirs is ever bound as an input. The driver makes the card wait for each one that is an input at one time and
		// an output at another, even when nothing touches it at the moment, and then parts go one by one after all: colliding four heads
		// took 1.4 ms instead of 0.35.
		for (std::size_t at = 0; at < longest; ++at) {
			const StrandInstance* boundHair = nullptr;
			std::size_t           boundPart = 0;
			const auto            pass = [&](Gpu::Shader a_shader, bool a_perPoint, const auto& a_wanted) {
				for (const auto& work : all) {
					if (at >= work.steps.size()) {
						continue;
					}
					auto& hair = *work.hair;
					for (std::size_t i = 0; i < hair.parts_.size(); ++i) {
						const auto& model = hair.model_->parts[i];
						if (!a_wanted(model.physics, work.steps[at])) {
							continue;
						}
						if (boundHair != &hair || boundPart != i) {
							const auto& part = hair.parts_[i];
							SetConstants(a_context, part.sim);
							SetSrvs(a_context, 4, { model.initialPositions.srv.Get(), model.restLengths.srv.Get(), model.varied.srv.Get(), nullptr, model.support.srv.Get(), model.neighbours.srv.Get() });
							SetSrvs(a_context, 12, { model.skinning.srv.Get() });
							SetUavs(a_context, { part.positions.uav.Get(), part.previous.uav.Get(), part.frames.uav.Get(), part.strandLevel.uav.Get(), part.pulls.uav.Get() });
							boundHair = &hair;
							boundPart = i;
						}
						hair.gpu_->Run(a_context, a_shader, model.paddedStrands / 64 * (a_perPoint ? hair.model_->vertsPerStrand : 1));
					}
				}
			};
			std::uint32_t shapePasses = 0;
			for (auto& work : all) {
				if (at < work.steps.size()) {
					work.hair->Begin(a_context, work.steps[at]);
					for (const auto& part : work.hair->model_->parts) {
						shapePasses = (std::max)(shapePasses, part.physics.shapePasses);
					}
				}
			}
			const auto always = [](const Physics&, const Step&) { return true; };
			const auto moves = [](const Physics&, const Step& a_step) { return !a_step.reset; };
			const auto gathers = [](const Physics& a_physics, const Step& a_step) { return !a_step.reset && a_physics.cohesion > 0 && a_step.seconds > 0; };
			pass(Gpu::kIntegrate, true, always);
			pass(Gpu::kStrandLevel, false, always);
			for (std::uint32_t round = 0; round < shapePasses; ++round) {
				pass(Gpu::kLocalShape, false, [&](const Physics& a_physics, const Step& a_step) { return !a_step.reset && round < a_physics.shapePasses; });
			}
			pass(Gpu::kKinks, false, moves);
			pass(Gpu::kGather, true, gathers);
			pass(Gpu::kTogether, true, gathers);
			pass(Gpu::kLength, true, moves);
			pass(Gpu::kLengthExact, false, moves);
			Unbind(a_context);
			for (auto& work : all) {
				if (at < work.steps.size()) {
					for (std::size_t i = 0; work.collider && i < work.hair->parts_.size(); ++i) {
						work.hair->Collide(a_context, *work.collider, i, work.steps[at]);
					}
					work.hair->End(work.steps[at]);
				}
			}
			Unbind(a_context);
		}
	}

	void StrandInstance::Begin(ID3D11DeviceContext* a_context, const Step& a_step)
	{
		if (a_step.reset) {
			for (std::size_t i = 0; i < parts_.size(); ++i) {
				const UINT all = std::bit_cast<UINT>(static_cast<float>(model_->vertsPerStrand));
				const UINT values[4]{ all, all, all, all };
				a_context->ClearUnorderedAccessViewUint(parts_[i].visible.uav.Get(), values);
				constexpr UINT nothing[4]{};
				a_context->ClearUnorderedAccessViewUint(parts_[i].settling.uav.Get(), nothing);
			}
		}
		const float inverseScale = 1.0f / frame_.head.scale;
		const Vec3  moved = (lastHead_.position - frame_.head.position) * inverseScale;  // last frame's origin, in this frame's space
		const auto  headAt = [&](float a_share) { return Pose{ Nlerp(lastHead_.rotation, frame_.head.rotation, a_share), moved * (1 - a_share), 1 }; };
		const Pose  headBefore = headAt(a_step.from);
		const Pose  head = headAt(a_step.to);
		const Mat4  headStep = Mat4::From(headBefore).AffineInverse() * Mat4::From(head);
		headBack_ = headStep.AffineInverse();
		const Vec3 up = Up(frame_.gravity);
		const Vec3 risen = up * Dot(head.position - headBefore.position, up);

		for (std::size_t i = 0; i < parts_.size(); ++i) {
			auto&          part = parts_[i];
			const auto&    model = model_->parts[i];
			const Physics& physics = model.physics;
			const float    carried = a_step.along ? 1.0f : Carried(physics, headSpeed_);

			SimConstants constants = Strands(model_->vertsPerStrand);
			constants.shape = { physics.damping, 2 * PullFor(0.5f * physics.stiffness, a_step.seconds * 120), 1 - std::pow(1 - physics.rootHold, a_step.seconds * 60), physics.rootRange };
			constants.gravityTimeTip.y = a_step.seconds;
			constants.simInts[0] = 2;
			constants.shock = { carried, a_step.seconds * 120, a_step.along && a_step.first ? 1.0f : 0.0f, physics.variety };
			if (a_step.first && !a_step.along) {
				constants.kick = Pad((Own(physics, headSpeed_, up) - Own(physics, lastSpeed_, up)) * (inverseScale * (1 - physics.shock) * Suddenness(physics, jolt_) * (lastStep_ > 0 ? lastStep_ : a_step.seconds)));
			}
			constants.headStep = headStep;
			part.risen = risen * ((1 - carried) * (1 - physics.bounce));
			constants.risen = Pad(part.risen);
			constants.upright = upright_;
			constants.keepOffFace = { a_step.seconds > 0 ? 1 - std::pow(1 - 0.12f * physics.keepOffFace * offFace_, a_step.seconds * 120) : 0.0f, kMayFall, kFarthest, 1 - std::pow(1 - physics.cohesion, a_step.seconds * 60) };
			if (!a_step.along) {
				constants.carried = Pad(up * (Dot(Own(physics, headSpeed_, up), up) * inverseScale * (1 - physics.shock) * kStillAir * a_step.seconds));
			}
			constants.reset = a_step.reset ? 1.0f : 0.0f;
			constants.clampDelta = (std::max)(physics.maxSpeed * inverseScale * a_step.seconds, 1e-4f);
			constants.stepRatio = a_step.forget ? 0.0f : lastStep_ > 0 ? a_step.seconds / lastStep_ : 1.0f;
			constants.gravity = Pad(frame_.gravity * (physics.weight * inverseScale), physics.styleHold * Support(physics, lift_));
			constants.besideFace = Pad(BesideFace(frame_.gravity, head.rotation, physics.keepOffFace) * (physics.weight * inverseScale));
			constants.originShift = a_step.first ? Pad(moved) : Vec4{};
			constants.bones[0] = Mat4::From(head);
			if (a_step.seconds > 0) {
				FillWind(constants, frame_.wind * (physics.wind * inverseScale), frame_.time, model.segmentLength);
			}
			Gpu::Upload(a_context, part.sim, &constants, sizeof(constants));
		}
	}

	void StrandInstance::End(const Step& a_step)
	{
		lastStep_ = a_step.length > 0 ? a_step.length : lastStep_;
		lastHead_ = a_step.arrives ? frame_.head : lastHead_;
	}

	void StrandInstance::Collide(ID3D11DeviceContext* a_context, const MeshCollider& a_collider, std::size_t a_part, const Step& a_step)
	{
		auto&       part = parts_[a_part];
		const auto& model = model_->parts[a_part];
		const Vec3  moved = (lastHead_.position - frame_.head.position) / frame_.head.scale;

		SdfConstants constants{};
		// The field is built for the end of the frame; the body gets there in a straight line.
		constants.SetVolume(a_collider.GetVolume(), moved * (1 - a_step.to));
		constants.margin = model_->collision.margin;
		constants.vertsPerStrand = static_cast<int>(model_->vertsPerStrand);
		constants.totalVertices = static_cast<int>(model.paddedStrands * model_->vertsPerStrand);
		constants.friction = model.physics.friction;
		constants.deepestRest = 0.3f;
		constants.strandStride = 1;
		constants.originShift = a_step.first ? moved : Vec3{};
		constants.activity = a_step.along ? -1.0f : activity_;
		constants.thickness = model_->collision.thickness;
		constants.headAt = moved * (1 - a_step.to);
		constants.headTurn = Nlerp(lastHead_.rotation, frame_.head.rotation, a_step.to);
		constants.scalpCenter = constants.headAt + constants.headTurn.Rotate(kScalpCenter);
		const Pose chest = Chest();
		constants.SetChest(chest.position + moved * (1 - a_step.to), chest.rotation);
		if (!a_step.along) {
			const float shock = Carried(model.physics, headSpeed_);
			const Mat4  one;
			for (int r = 0; r < 4; ++r) {
				for (int c = 0; c < 4; ++c) {
					constants.bodyMove.m[r][c] = a_step.share * (one.m[r][c] - bodyBack_.m[r][c]);
					constants.bodyStep.m[r][c] = constants.bodyMove.m[r][c] - shock * (one.m[r][c] - headBack_.m[r][c]);
				}
			}
			constants.bodyStep.m[3][0] -= part.risen.x;
			constants.bodyStep.m[3][1] -= part.risen.y;
			constants.bodyStep.m[3][2] -= part.risen.z;
		}
		Gpu::Upload(a_context, part.sdf, &constants, sizeof(constants));

		ID3D11SamplerState* const sampler = gpu_->LinearSampler();
		a_context->CSSetSamplers(0, 1, &sampler);
		SetConstants(a_context, part.sdf);
		SetSrvs(a_context, 3, { model.layers.srv.Get(), a_collider.Draped(), nullptr, model.initialPositions.srv.Get() });
		SetUavs(a_context, { part.positions.uav.Get(), part.previous.uav.Get(), nullptr, part.margins.uav.Get(), part.visible.uav.Get(), part.settling.uav.Get() });
		const std::uint32_t groups = model.paddedStrands / 64;
		gpu_->Run(a_context, a_step.reset ? Gpu::kSdfMeasure : Gpu::kSdfCollide, a_step.reset ? groups * model_->vertsPerStrand : groups);
	}
}
