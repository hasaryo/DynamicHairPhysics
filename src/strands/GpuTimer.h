#pragma once

#include "Gpu.h"

#include <array>
#include <memory>

namespace DynamicHairPhysics::Strands
{
	// What something costs the graphics card, averaged over about a second. Nothing waits for the card.
	class GpuTimer
	{
	public:
		explicit GpuTimer(std::shared_ptr<const Gpu> a_gpu) : gpu_(std::move(a_gpu)) {}

		// Around it, once a frame. Throws GpuError.
		void Begin(ID3D11DeviceContext* a_context);
		void End(ID3D11DeviceContext* a_context);

		[[nodiscard]] double Milliseconds() const { return average_; }  // 0: not known yet

	private:
		struct Frame
		{
			ComPtr<ID3D11Query> disjoint, begin, end;
			bool                asked{ false };
		};
		void Collect(ID3D11DeviceContext* a_context, Frame& a_frame);

		std::shared_ptr<const Gpu> gpu_;
		std::array<Frame, 6>       frames_;
		std::size_t                now_{ 0 };
		bool                       measuring_{ false };
		double                     average_{ 0 };
	};
}
