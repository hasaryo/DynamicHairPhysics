#pragma once

#include "VectorMath.h"

#include <array>
#include <cstddef>
#include <deque>
#include <vector>

namespace DynamicHairPhysics::Strands
{
	// Shows what comes back from the graphics card at an even pace, however unevenly it arrives: one frame late, or three. Always
	// showing the newest would make hair jerk each time that changes.
	class Playback
	{
	public:
		// a_time: of the simulation, in seconds. Each later than the one before.
		void Add(double a_time, std::vector<Vec4> a_places);
		// a_now: how far the simulation has got. False while there is nothing to show.
		bool Show(double a_now, std::vector<Vec4>& a_out);
		void Clear() { *this = {}; }
		// One that is not needed any more, to read the next one into.
		[[nodiscard]] std::vector<Vec4> Spare();

		[[nodiscard]] double Late() const { return late_; }  // seconds behind the simulation

	private:
		struct Sample
		{
			double            time;
			std::vector<Vec4> places;
		};
		std::deque<Sample>             samples_;
		std::vector<std::vector<Vec4>> spare_;
		std::array<double, 32>         lately_{};  // how late the newest was, the last times
		std::size_t                    shown_{ 0 };
		double                         late_{ 0 };
		double                         now_{ 0 };
	};
}
