#include "Parallel.h"

#include <Windows.h>

#include <exception>
#include <mutex>
#include <system_error>
#include <thread>
#include <vector>

namespace DynamicHairPhysics::Strands
{
	void InParallel(std::uint32_t a_count, const std::function<void(Pieces&)>& a_do, std::uint32_t a_size)
	{
		Pieces             pieces(a_count, a_size);
		std::exception_ptr failure;
		std::mutex         lock;
		const auto         work = [&] {
			try {
				a_do(pieces);
			} catch (...) {
				const std::scoped_lock guard(lock);
				failure = std::current_exception();
			}
		};
		{
			const int                 priority = GetThreadPriority(GetCurrentThread());
			std::vector<std::jthread> more;
			try {
				for (unsigned i = 1; i < std::clamp(std::thread::hardware_concurrency() / 2, 1u, 8u); ++i) {
					more.emplace_back([&] {
						SetThreadPriority(GetCurrentThread(), priority);
						work();
					});
				}
			} catch (const std::system_error&) {
				// Then with those there are.
			}
			work();
		}
		if (failure) {
			std::rethrow_exception(failure);
		}
	}
}
