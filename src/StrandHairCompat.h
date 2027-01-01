#pragma once

namespace DynamicHairPhysics::StrandHairCompat
{
	[[nodiscard]] inline bool IsInstalled()
	{
		return ::GetModuleHandleA("StrandHair.dll") != nullptr;
	}

	// StrandHair draws this actor's hair as strands of its own: the mesh is not seen, so there is nothing to simulate.
	// The answer changes (distance, headgear, its settings), so ask again; false when it is not installed. Main thread only.
	[[nodiscard]] inline bool DrawsHairOf(RE::Actor* a_actor)
	{
		using IsHandlingActorFn = bool (*)(RE::Actor*);
		static const auto isHandlingActor = []() -> IsHandlingActorFn {
			const HMODULE mod = ::GetModuleHandleA("StrandHair.dll");
			return mod ? reinterpret_cast<IsHandlingActorFn>(::GetProcAddress(mod, "StrandHair_IsHandlingActor")) : nullptr;
		}();
		return isHandlingActor && a_actor && isHandlingActor(a_actor);
	}
}
