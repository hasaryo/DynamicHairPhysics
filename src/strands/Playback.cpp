#include "Playback.h"

#include <algorithm>
#include <utility>

namespace DynamicHairPhysics::Strands
{
	namespace
	{
		constexpr double kCatchUp = 0.1;   // of the time that passes: no one sees hair move that much faster
		constexpr double kSame = 1e-6;     // seconds
	}

	void Playback::Add(double a_time, std::vector<Vec4> a_places)
	{
		if (!samples_.empty() && (a_time <= samples_.back().time || a_places.size() != samples_.back().places.size())) {
			samples_.clear();
		}
		samples_.push_back({ a_time, std::move(a_places) });
	}

	bool Playback::Show(double a_now, std::vector<Vec4>& a_out)
	{
		if (samples_.empty()) {
			return false;
		}
		// As late as the latest of the last ones was. Less only when there has not been one like it for a while.
		lately_[shown_++ % lately_.size()] = (std::max)(a_now - samples_.back().time, 0.0);
		late_ = (std::max)(*std::ranges::max_element(lately_), late_ - kCatchUp * (std::max)(a_now - now_, 0.0));
		now_ = a_now;
		const double wanted = a_now - late_ + kSame;
		while (samples_.size() > 1 && samples_[1].time <= wanted) {
			if (spare_.size() < 2) {
				spare_.push_back(std::move(samples_.front().places));
			}
			samples_.pop_front();
		}
		const auto& from = samples_.front();
		a_out.resize(from.places.size());
		if (samples_.size() == 1 || wanted <= from.time) {
			std::ranges::copy(from.places, a_out.begin());
			return true;
		}
		const auto& to = samples_[1];
		const auto  share = static_cast<float>((wanted - from.time) / (to.time - from.time));
		for (std::size_t i = 0; i < a_out.size(); ++i) {
			const auto &a = from.places[i], &b = to.places[i];
			a_out[i] = { a.x + (b.x - a.x) * share, a.y + (b.y - a.y) * share, a.z + (b.z - a.z) * share, a.w + (b.w - a.w) * share };
		}
		return true;
	}

	std::vector<Vec4> Playback::Spare()
	{
		if (spare_.empty()) {
			return {};
		}
		auto out = std::move(spare_.back());
		spare_.pop_back();
		return out;
	}
}
