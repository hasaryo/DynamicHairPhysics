#pragma once

#include "MeshCollider.h"
#include "StrandModel.h"

#include <span>

// From StrandHair (see NOTICE.txt): its HairInstance without what draws strands.
namespace DynamicHairPhysics::Strands
{
	// One actor's strands. Everything happens on the immediate context, on the thread that owns it.
	class StrandInstance
	{
	public:
		struct Frame
		{
			float seconds{ 0 };   // since the last frame. 0 while the game stands still: then hair does too, down to the last strand
			Pose  head;           // head-bone space to world
			Pose  body;           // any bone of the upper body, such as the chest: what hair rubs against
			Vec3  gravity{ 0, 0, -686.7f };  // units/s^2
			Vec3  wind;           // units/s^2 on a strand square to it
			float time{ 0 };      // running, for gusts
			float step{ 1.0f / 120 };  // seconds, about: how long a step of the physics may be, see StepFor()
			bool  cut{ false };   // no one saw how the head got here: hair keeps its shape and is there already
			bool  reset{ false }; // back to the authored pose
		};

		// Only uses the device, so any thread will do. Throws GpuError.
		StrandInstance(std::shared_ptr<const Gpu> a_gpu, std::shared_ptr<const StrandModel> a_model);

		// 1. Where the head is now. WorldToSim() is valid after this, for the collider's bones. False when there is no head there,
		// such as one that was cut off, which the game scales to nothing: leave out the rest then.
		bool                 BeginFrame(const Frame& a_frame);
		[[nodiscard]] Mat4   WorldToSim() const;
		[[nodiscard]] Stance Stands() const { return { Chest(), frame_.head.rotation }; }  // in the simulation, for the collider
		// The world the poses are given in has moved its origin by this much. Keeps numbers small far from the game's origin.
		void                 MoveOrigin(const Vec3& a_by);
		// The character has put something on: hair gets out of it faster than it moves on someone who only stands there, and even
		// while the game stands still.
		void                 Rouse();
		// 2. Physics. a_collider may be null; update it first.
		// Hair that starts out settles on whatever the character wears before anyone should see it. That takes as long as
		// kSettleSteps in one frame do, which in a game is felt; so a_most of them are done and the rest in the frames after, and
		// Ready() is false until then. Returns how many were done.
		static constexpr int kSettleSteps = 90;
		struct Task
		{
			StrandInstance*     hair;
			const MeshCollider* collider{ nullptr };
			int                 most{ kSettleSteps };
			int                 done{ 0 };  // of them
			bool                restarted{ false };  // it went back to the authored pose first
		};
		// Several heads take little longer than one: a pass over one hair's strands is over long before the card has something to do
		// for all of itself, and a pass has to wait for the one before only where that is about the same hair.
		static void        Simulate(ID3D11DeviceContext* a_context, std::span<Task> a_tasks);
		[[nodiscard]] bool Ready() const { return !resetting_ && settleLeft_ == 0; }

		// New physics numbers without restarting the hair: StrandModel::With() of the model it has.
		void SetModel(std::shared_ptr<const StrandModel> a_model) { model_ = std::move(a_model); }

		[[nodiscard]] const StrandModel& Model() const { return *model_; }
		[[nodiscard]] const Buffer&      Positions(std::size_t a_part) const { return parts_[a_part].positions; }  // of every point; w is unused
		[[nodiscard]] const Buffer&      Frames(std::size_t a_part) const { return parts_[a_part].frames; }  // the same: how the segment that leads to it is turned from the authored pose
		[[nodiscard]] const Buffer&      Visible(std::size_t a_part) const { return parts_[a_part].visible; }  // per strand, in points: from there on it is tucked into armor
		[[nodiscard]] Quat               HeadTurn() const { return frame_.head.rotation; }

	private:
		struct Part
		{
			Buffer positions, margins;                  // per point
			Buffer previous, frames, settling, pulls;   // the same
			Buffer strandLevel, visible;                // per strand
			Buffer sim, sdf;                            // constants
			Vec3   risen;                               // see SimConstants
		};
		// Part of what happens in a frame.
		struct Step
		{
			float seconds{ 0 };
			float from{ 1 }, to{ 1 };  // of the head's way in this frame
			bool  first{ false };      // of the frame
			bool  along{ false };      // hair goes along with the head as it is, and what it does then no one sees
			bool  forget{ false };     // how fast it was
			bool  reset{ false };
			float share{ 1 };          // of the frame
			float length{ 0 };         // seconds, for the step after it to go by. 0: there was none
			bool  arrives{ false };    // the head is where it is now, for the steps after it
		};

		// The steps of this frame. a_done: how many of them are for settling.
		[[nodiscard]] std::vector<Step> Steps(const MeshCollider* a_collider, int a_most, int& a_done);
		void                            Begin(ID3D11DeviceContext* a_context, const Step& a_step);
		void                            End(const Step& a_step);
		void                            Collide(ID3D11DeviceContext* a_context, const MeshCollider& a_collider, std::size_t a_part, const Step& a_step);
		[[nodiscard]] Pose              Chest() const;  // in the simulation

		std::shared_ptr<const Gpu>         gpu_;
		std::shared_ptr<const StrandModel> model_;
		std::vector<Part>                  parts_;

		Frame frame_;
		Pose  lastHead_;
		Mat4  upright_;
		float offFace_{ 1 };  // 0..1: how much of keepOffFace there is. Less when the character leans
		Mat4  bodyBack_;  // this frame's simulation space: where a point on the body was last frame
		Mat4  headBack_;  // the same for the head, for one step
		float jolt_{ 0 };  // units/s^2: how hard the head was moved this frame
		Vec3  headSpeed_;
		Vec3  lastSpeed_;  // the frame before
		float lift_{ 0 };  // how hard the head is lifted, in units of gravity: -1 in free fall
		Vec3  usualSpeed_;     // smoothed
		float activity_{ 1 };  // 0 standing still, 1 moving about
		bool  resetting_{ true };
		int   settleLeft_{ 0 };
		int   adaptLeft_{ 0 };       // steps to get out of clothes that were put on while the game stands still
		bool  along_{ false };       // in this frame, see Step
		bool  waits_{ false };       // no time passes and no one moves: nor does hair
		bool  speedKnown_{ false };  // the head's. Not after a cut
		float lastStep_{ 0 };
	};
}
