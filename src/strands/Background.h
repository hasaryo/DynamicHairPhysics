#pragma once

#include "Gpu.h"

#include <atomic>
#include <condition_variable>
#include <deque>
#include <exception>
#include <format>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

// From StrandHair (see NOTICE.txt): its Worker.
namespace DynamicHairPhysics::Strands
{
	// One thread for what would make the game stutter: finding strands, sorting out armor meshes, making buffers.
	class Background
	{
	public:
		using Job = std::move_only_function<void()>;

		[[nodiscard]] static Background& Get();

		// The newest first: who goes through many hairs in character creation wants the one they are at now. A job must not throw.
		void Run(Job a_job);

	private:
		Background();
		void Loop();

		std::mutex              lock_;
		std::condition_variable wake_;
		std::deque<Job>         jobs_;
	};

	// Something made in the background for whoever asked, who may be gone by the time it is done.
	template <class T>
	class Later
	{
	public:
		template <class F>
		[[nodiscard]] static std::shared_ptr<Later> Make(F&& a_make)
		{
			auto out = std::make_shared<Later>();
			Background::Get().Run([out, make = std::forward<F>(a_make)]() mutable {
				try {
					out->made_ = make();
				} catch (const GpuError& e) {
					out->error_ = std::format("no {} (error {:08X})", e.what, static_cast<std::uint32_t>(e.result));
				} catch (const std::exception& e) {
					out->error_ = e.what();
				}
				out->done_ = true;
			});
			return out;
		}

		[[nodiscard]] bool               Done() const { return done_; }
		[[nodiscard]] const std::string& Error() const { return error_; }  // empty if there was none
		[[nodiscard]] T                  Take() { return std::move(made_); }

	private:
		T                made_{};
		std::string      error_;
		std::atomic_bool done_{ false };
	};
}
