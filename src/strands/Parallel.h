#pragma once

#include <algorithm>
#include <atomic>
#include <cstdint>
#include <functional>

// From StrandHair (see NOTICE.txt).
namespace DynamicHairPhysics::Strands
{
	// Work on 0..count that can be done in any order, handed out piece by piece.
	class Pieces
	{
	public:
		explicit Pieces(std::uint32_t a_count, std::uint32_t a_size = 64) : count_(a_count), size_(a_size) {}

		// False when none is left.
		bool Take(std::uint32_t& a_begin, std::uint32_t& a_end)
		{
			a_begin = next_.fetch_add(size_);
			a_end = (std::min)(a_begin + size_, count_);
			return a_begin < count_;
		}

	private:
		std::uint32_t              count_, size_;
		std::atomic<std::uint32_t> next_{ 0 };
	};

	// Runs a_do(pieces) on this thread and some more, no more important than this one: the game goes first. At most half of what
	// the processor has.
	void InParallel(std::uint32_t a_count, const std::function<void(Pieces&)>& a_do, std::uint32_t a_size = 64);
}
