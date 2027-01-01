#include "HeadgearInterop.h"
#include "SMFMenu.h"
#include "Settings.h"
#include "SimulationManager.h"
#include "TressFxMode.h"

#include <mutex>

namespace
{
	bool SetupLog()
	{
		auto path = logs::log_directory();
		if (!path) {
			return false;
		}

		*path /= "DynamicHairPhysics.log";

		auto sink = std::make_shared<spdlog::sinks::basic_file_sink_mt>(path->string(), true);
		auto logger = std::make_shared<spdlog::logger>("global", std::move(sink));

		logger->set_level(spdlog::level::info);
		logger->flush_on(spdlog::level::info);
		logger->set_pattern("[%Y-%m-%d %H:%M:%S.%e] [%l] %v");

		spdlog::set_default_logger(std::move(logger));
		return true;
	}

	void OnSKSEMessage(SKSE::MessagingInterface::Message* a_msg)
	{
		if (!a_msg) {
			return;
		}

		switch (a_msg->type) {
		case SKSE::MessagingInterface::kPostLoad:
			logs::info("SKSE event: kPostLoad");
			DynamicHairPhysics::HeadgearInterop::InitializeAtPostLoad();
			break;

		case SKSE::MessagingInterface::kPostPostLoad:
			logs::info("SKSE event: kPostPostLoad");
			DynamicHairPhysics::HeadgearInterop::InitializeAtPostPostLoad();
			break;

		case SKSE::MessagingInterface::kDataLoaded:
			logs::info("SKSE event: kDataLoaded");
			DynamicHairPhysics::SimulationManager::Register();
			DynamicHairPhysics::SMFMenu::Register();
			break;

		case SKSE::MessagingInterface::kPostLoadGame:
			logs::info("SKSE event: kPostLoadGame (success={})", a_msg->data != nullptr);
			if (a_msg->data != nullptr) {
				DynamicHairPhysics::SimulationManager::OnPostLoadGame();
			}
			break;

		case SKSE::MessagingInterface::kNewGame:
			logs::info("SKSE event: kNewGame");
			DynamicHairPhysics::SimulationManager::OnNewGame();
			break;

		default:
			break;
		}
	}
}

// For mods that keep hair out of armor: whether this one already does that for the actor's hair, as it does in the "AMD TressFX" physics
// mode. It is false for hair that the SMP like physics moves. Any thread; the answer changes as the player changes settings, so ask
// again each frame. Keep the name and signature.
extern "C" __declspec(dllexport) bool DynamicHairPhysics_IsHandlingActor(RE::Actor* a_actor)
{
	static std::once_flag asked;
	std::call_once(asked, [] { logs::info("Another mod asks whose hair is kept out of armor here"); });
	return a_actor && DynamicHairPhysics::TressFx::KeepsOutOfArmor(a_actor->GetFormID());
}

SKSE_PLUGIN_LOAD(const SKSE::LoadInterface* a_skse)
{
	SKSE::Init(a_skse, SKSE::InitInfo{ .log = false });

	if (!SetupLog()) {
		return false;
	}

	const auto runtimeVer = REL::Module::get().version();
	logs::info(
		"{} v{} loaded | Skyrim runtime v{}",
		SKSE::GetPluginName(),
		SKSE::GetPluginVersion().string("."),
		runtimeVer.string("."));

	DynamicHairPhysics::Settings::Load();

	if (const auto* messaging = SKSE::GetMessagingInterface()) {
		if (!messaging->RegisterListener(OnSKSEMessage)) {
			logs::error("Failed to register SKSE messaging listener");
			return false;
		}
		logs::info("Registered SKSE messaging listener");
	} else {
		logs::error("SKSE::GetMessagingInterface() returned null");
		return false;
	}

	return true;
}
