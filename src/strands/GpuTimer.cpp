#include "GpuTimer.h"

namespace DynamicHairPhysics::Strands
{
	void GpuTimer::Begin(ID3D11DeviceContext* a_context)
	{
		now_ = (now_ + 1) % frames_.size();
		auto& frame = frames_[now_];
		if (!frame.disjoint) {
			const auto query = [&](D3D11_QUERY a_kind, ComPtr<ID3D11Query>& a_out) {
				const D3D11_QUERY_DESC desc{ a_kind, 0 };
				if (const HRESULT result = gpu_->Device()->CreateQuery(&desc, &a_out); FAILED(result)) {
					throw GpuError{ "timer", result };
				}
			};
			query(D3D11_QUERY_TIMESTAMP, frame.begin);
			query(D3D11_QUERY_TIMESTAMP, frame.end);
			query(D3D11_QUERY_TIMESTAMP_DISJOINT, frame.disjoint);
		}
		Collect(a_context, frame);
		measuring_ = !frame.asked;  // six frames later the card is not done? Then this one is not measured
		if (measuring_) {
			a_context->Begin(frame.disjoint.Get());
			a_context->End(frame.begin.Get());
		}
	}

	void GpuTimer::End(ID3D11DeviceContext* a_context)
	{
		if (measuring_) {
			auto& frame = frames_[now_];
			a_context->End(frame.end.Get());
			a_context->End(frame.disjoint.Get());
			frame.asked = true;
			measuring_ = false;
		}
	}

	void GpuTimer::Collect(ID3D11DeviceContext* a_context, Frame& a_frame)
	{
		if (!a_frame.asked) {
			return;
		}
		D3D11_QUERY_DATA_TIMESTAMP_DISJOINT whole{};
		UINT64                              begin = 0, end = 0;
		const auto                          read = [&](ID3D11Query* a_query, auto& a_out) { return a_context->GetData(a_query, &a_out, sizeof(a_out), D3D11_ASYNC_GETDATA_DONOTFLUSH) == S_OK; };
		if (!read(a_frame.disjoint.Get(), whole) || !read(a_frame.begin.Get(), begin) || !read(a_frame.end.Get(), end)) {
			return;
		}
		a_frame.asked = false;
		if (!whole.Disjoint && whole.Frequency && end >= begin) {
			const double took = static_cast<double>(end - begin) * 1000 / static_cast<double>(whole.Frequency);
			average_ = average_ > 0 ? average_ + (took - average_) * 0.02 : took;
		}
	}
}
