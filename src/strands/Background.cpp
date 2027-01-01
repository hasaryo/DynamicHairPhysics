#include "Background.h"

#include <thread>

namespace DynamicHairPhysics::Strands
{
	Background& Background::Get()
	{
		// Never destroyed: joining a thread while the game unloads its libraries hangs it.
		static auto* background = new Background;
		return *background;
	}

	Background::Background()
	{
		std::thread([this] { Loop(); }).detach();
	}

	void Background::Run(Job a_job)
	{
		{
			const std::scoped_lock guard(lock_);
			jobs_.push_front(std::move(a_job));
		}
		wake_.notify_one();
	}

	void Background::Loop()
	{
		::SetThreadPriority(::GetCurrentThread(), THREAD_PRIORITY_BELOW_NORMAL);
		for (;;) {
			Job job;
			{
				std::unique_lock guard(lock_);
				wake_.wait(guard, [&] { return !jobs_.empty(); });
				job = std::move(jobs_.front());
				jobs_.pop_front();
			}
			job();
		}
	}
}
