#include "HeadgearInterop.h"
#include "MeshUpdater.h"
#include "Settings.h"
#include "SimulationManager.h"

#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <Windows.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <mutex>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <utility>

namespace DynamicHairPhysics::HeadgearInterop
{
	namespace
	{
		using Slot = RE::BGSBipedObjectForm::BipedObjectSlot;
		using SlotMask = REX::TEnumSet<Slot, std::uint32_t>;

		struct ActorInteropState
		{
			std::unordered_map<const RE::BSDynamicTriShape*, CachedInteropPose> shapes;
		};

		std::atomic<bool>          g_dhhModulePresent{ false };
		std::atomic<bool>          g_listenerRegistered{ false };
		std::atomic<bool>          g_interopActive{ false };
		std::atomic<DhhStatus>     g_dhhStatus{ DhhStatus::kNotInstalled };
		std::atomic<std::uint32_t> g_negotiatedVersion{ 0 };
		std::atomic<std::uint64_t> g_poseRevisionCounter{ 0 };

		std::mutex                                         g_interopMutex;
		std::unordered_map<RE::FormID, ActorInteropState>  g_actorInteropPoses;

		bool ContainsCaseInsensitive(std::string_view a_haystack, std::string_view a_needle)
		{
			if (a_needle.empty() || a_haystack.size() < a_needle.size()) {
				return false;
			}
			const auto it = std::search(
				a_haystack.begin(),
				a_haystack.end(),
				a_needle.begin(),
				a_needle.end(),
				[](char a_c1, char a_c2) {
					return std::tolower(static_cast<unsigned char>(a_c1)) ==
					       std::tolower(static_cast<unsigned char>(a_c2));
				});
			return it != a_haystack.end();
		}

		std::string_view GetArmorEditorID(const RE::TESObjectARMO* a_armor)
		{
			if (!a_armor) {
				return {};
			}
			if (const char* rawEdid = a_armor->GetFormEditorID(); rawEdid && rawEdid[0] != '\0') {
				return rawEdid;
			}
			using GetFormEditorIDFn = const char* (*)(std::uint32_t);
			static const auto po3GetFormEditorID = []() -> GetFormEditorIDFn {
				if (const HMODULE mod = ::GetModuleHandleA("po3_Tweaks")) {
					return reinterpret_cast<GetFormEditorIDFn>(::GetProcAddress(mod, "GetFormEditorID"));
				}
				return nullptr;
			}();
			if (po3GetFormEditorID) {
				if (const char* po3Edid = po3GetFormEditorID(a_armor->GetFormID()); po3Edid && po3Edid[0] != '\0') {
					return po3Edid;
				}
			}
			return {};
		}

		bool IsWigArmor(const RE::TESObjectARMO* a_armor, RE::TESRace* a_race)
		{
			if (!a_armor) {
				return false;
			}
			if (DhhCompat::IsInstalled()) {
				// Same wig rules as Dynamic Helmet Hair (sWigKeywords, force lists).
				return DhhCompat::IsWigArmor(a_armor, a_race);
			}

			auto matchesWigText = [](std::string_view a_text) {
				if (a_text.empty()) {
					return false;
				}
				return ContainsCaseInsensitive(a_text, "wig") && !ContainsCaseInsensitive(a_text, "twig");
			};

			const std::uint32_t numKw = a_armor->GetNumKeywords();
			for (std::uint32_t i = 0; i < numKw; ++i) {
				const auto kw = a_armor->GetKeywordAt(i);
				if (kw && *kw && !(*kw)->formEditorID.empty()) {
					if (matchesWigText((*kw)->formEditorID.c_str())) {
						return true;
					}
				}
			}

			const char*            rawName = a_armor->GetName();
			const std::string_view name = rawName ? rawName : "";
			const std::string_view edid = GetArmorEditorID(a_armor);
			if (matchesWigText(name) || matchesWigText(edid)) {
				return true;
			}

			for (const auto* arma : a_armor->armorAddons) {
				if (!arma || (a_race && !arma->IsValidRace(a_race))) {
					continue;
				}
				const char* mPath = arma->bipedModels[RE::SEXES::kMale].GetModel();
				const char* fPath = arma->bipedModels[RE::SEXES::kFemale].GetModel();
				if ((mPath && matchesWigText(mPath)) || (fPath && matchesWigText(fPath))) {
					return true;
				}
			}

			return false;
		}

		void MarkInteropActive(std::uint32_t a_version, std::uint32_t a_caps)
		{
			g_negotiatedVersion.store(a_version, std::memory_order_release);
			const bool wasActive = g_interopActive.exchange(true, std::memory_order_acq_rel);
			g_dhhStatus.store(DhhStatus::kInteropActive, std::memory_order_release);
			if (!wasActive) {
				logs::info(
					"[HeadgearInterop] Dynamic Helmet Hair handshake active (version={}, caps=0x{:08X})",
					a_version,
					a_caps);
			}
		}

		void OnDhhMessage(SKSE::MessagingInterface::Message* a_msg)
		{
			if (!a_msg) {
				return;
			}

			switch (static_cast<DhhDshInterop::MessageType>(a_msg->type)) {
			case DhhDshInterop::MessageType::kQueryInterop:
				if (a_msg->data && a_msg->dataLen >= sizeof(DhhDshInterop::HandshakePayload)) {
					const auto* payload = static_cast<const DhhDshInterop::HandshakePayload*>(a_msg->data);
					if (payload->version == DhhDshInterop::kProtocolVersion &&
					    payload->structSize >= sizeof(DhhDshInterop::HandshakePayload)) {
						MarkInteropActive(payload->version, payload->capabilities);
						if (const auto* messaging = SKSE::GetMessagingInterface()) {
							DhhDshInterop::HandshakePayload reply{};
							messaging->Dispatch(
								static_cast<std::uint32_t>(DhhDshInterop::MessageType::kInteropReady),
								&reply,
								sizeof(reply),
								kDhhPluginName);
						}
					}
				}
				break;

			case DhhDshInterop::MessageType::kInteropReady:
				if (a_msg->data && a_msg->dataLen >= sizeof(DhhDshInterop::HandshakePayload)) {
					const auto* payload = static_cast<const DhhDshInterop::HandshakePayload*>(a_msg->data);
					if (payload->version == DhhDshInterop::kProtocolVersion &&
					    payload->structSize >= sizeof(DhhDshInterop::HandshakePayload)) {
						MarkInteropActive(payload->version, payload->capabilities);
					}
				}
				break;

			case DhhDshInterop::MessageType::kActorHeadgearPoseUpdate:
				if (a_msg->data && a_msg->dataLen >= sizeof(DhhDshInterop::ActorHeadgearPosePayload)) {
					const auto* payload = static_cast<const DhhDshInterop::ActorHeadgearPosePayload*>(a_msg->data);
					if (payload->version == DhhDshInterop::kProtocolVersion &&
					    payload->structSize >= sizeof(DhhDshInterop::ActorHeadgearPosePayload) &&
					    payload->actorFormID != 0 &&
					    payload->shapePtr != nullptr &&
					    payload->vertexCount > 0 &&
					    payload->fittedHeadPositions != nullptr) {
						const auto*       shape = static_cast<const RE::BSDynamicTriShape*>(payload->shapePtr);
						CachedInteropPose entry;
						entry.headgearFormID = payload->headgearFormID;
						entry.shapeName = (payload->shapeName && payload->shapeName[0] != '\0') ? payload->shapeName : "";
						entry.vertexCount = payload->vertexCount;
						entry.isHoodMode = (payload->isHoodMode != 0);
						entry.hasHelmetShell = (payload->hasHelmetShell != 0);
						entry.helmetShell.valid = entry.hasHelmetShell;
						entry.helmetShell.center = {
							payload->helmetShellCenter.x,
							payload->helmetShellCenter.y,
							payload->helmetShellCenter.z
						};
						entry.helmetShell.radii = {
							payload->helmetShellRadii.x,
							payload->helmetShellRadii.y,
							payload->helmetShellRadii.z
						};
						entry.helmetRimMinZ = payload->helmetRimMinZ;
						entry.poseRevision = g_poseRevisionCounter.fetch_add(1, std::memory_order_relaxed) + 1;

						entry.fittedHeadPositions.resize(payload->vertexCount);
						for (std::uint32_t i = 0; i < payload->vertexCount; ++i) {
							entry.fittedHeadPositions[i] = {
								payload->fittedHeadPositions[i].x,
								payload->fittedHeadPositions[i].y,
								payload->fittedHeadPositions[i].z
							};
						}

						if (payload->fittedSkinPositions) {
							entry.fittedSkinPositions.resize(payload->vertexCount);
							for (std::uint32_t i = 0; i < payload->vertexCount; ++i) {
								entry.fittedSkinPositions[i] = {
									payload->fittedSkinPositions[i].x,
									payload->fittedSkinPositions[i].y,
									payload->fittedSkinPositions[i].z
								};
							}
						}

						if (payload->interiorPinWeights) {
							entry.interiorPinWeights.assign(
								payload->interiorPinWeights,
								payload->interiorPinWeights + payload->vertexCount);
						} else {
							entry.interiorPinWeights.assign(payload->vertexCount, 0.0f);
						}

						{
							std::scoped_lock lock(g_interopMutex);
							g_actorInteropPoses[payload->actorFormID].shapes.insert_or_assign(shape, std::move(entry));
						}

						SimulationManager::OnInteropPoseUpdated(payload->actorFormID);
					}
				}
				break;

			case DhhDshInterop::MessageType::kActorHeadgearCleared:
				if (a_msg->data && a_msg->dataLen >= sizeof(DhhDshInterop::ActorHeadgearClearedPayload)) {
					const auto* payload = static_cast<const DhhDshInterop::ActorHeadgearClearedPayload*>(a_msg->data);
					if (payload->version == DhhDshInterop::kProtocolVersion && payload->actorFormID != 0) {
						CleanupActor(payload->actorFormID);
						SimulationManager::OnInteropPoseCleared(payload->actorFormID);
					}
				}
				break;

			case DhhDshInterop::MessageType::kQueryOriginalRestPose:
				if (a_msg->data && a_msg->dataLen >= sizeof(DhhDshInterop::OriginalRestPoseQueryPayload)) {
					auto* payload = static_cast<DhhDshInterop::OriginalRestPoseQueryPayload*>(a_msg->data);
					if (payload->version == DhhDshInterop::kProtocolVersion &&
					    payload->structSize >= sizeof(DhhDshInterop::OriginalRestPoseQueryPayload) &&
					    payload->actorFormID != 0 &&
					    payload->shapePtr != nullptr &&
					    payload->outSkinPositions != nullptr &&
					    payload->vertexCount > 0) {
						std::vector<Math::Vec3> origPos;
						const auto*             shape = static_cast<const RE::BSDynamicTriShape*>(payload->shapePtr);
						if (MeshUpdater::TryGetOriginalPositions(
								payload->actorFormID,
								shape,
								payload->expectedDynamicDataPtr,
								origPos) &&
						    origPos.size() == payload->vertexCount) {
							for (std::uint32_t i = 0; i < payload->vertexCount; ++i) {
								payload->outSkinPositions[i] = { origPos[i].x, origPos[i].y, origPos[i].z };
							}
							payload->outHandled = 1;
						}
					}
				}
				break;

			default:
				break;
			}
		}
	}

	void InitializeAtPostLoad()
	{
		const bool present =
			(::GetModuleHandleW(L"DynamicHelmetHair.dll") != nullptr) ||
			(::GetModuleHandleW(L"DynamicHelmetHair") != nullptr);
		g_dhhModulePresent.store(present, std::memory_order_release);
		DhhCompat::Initialize();

		if (!present) {
			g_dhhStatus.store(DhhStatus::kNotInstalled, std::memory_order_release);
			logs::info("[HeadgearInterop] DynamicHelmetHair.dll not detected; standalone mode");
			return;
		}

		g_dhhStatus.store(DhhStatus::kDetectedLegacyFallback, std::memory_order_release);
		logs::info("[HeadgearInterop] DynamicHelmetHair.dll detected; companion mode unless a DHP interop handshake answers");

		if (const auto* messaging = SKSE::GetMessagingInterface()) {
			if (messaging->RegisterListener(kDhhPluginName, OnDhhMessage)) {
				g_listenerRegistered.store(true, std::memory_order_release);
			} else {
				logs::warn("[HeadgearInterop] Failed to register listener for '{}'; staying in legacy safe fallback", kDhhPluginName);
			}
		}
	}

	void InitializeAtPostPostLoad()
	{
		if (!g_dhhModulePresent.load(std::memory_order_acquire) ||
		    !g_listenerRegistered.load(std::memory_order_acquire)) {
			return;
		}

		if (const auto* messaging = SKSE::GetMessagingInterface()) {
			DhhDshInterop::HandshakePayload payload{};
			const bool                      dispatched = messaging->Dispatch(
				static_cast<std::uint32_t>(DhhDshInterop::MessageType::kQueryInterop),
				&payload,
				sizeof(payload),
				kDhhPluginName);
			logs::info(
				"[HeadgearInterop] Dispatched kQueryInterop to '{}' (dispatched={}, status={}, proto=v{})",
				kDhhPluginName,
				dispatched,
				DhhStatusToString(GetDhhStatus()),
				GetNegotiatedVersion());
		}
	}

	DhhStatus GetDhhStatus() noexcept
	{
		return g_dhhStatus.load(std::memory_order_acquire);
	}

	bool IsDhhCompanionMode() noexcept
	{
		return DhhCompat::IsInstalled() &&
		       GetDhhStatus() == DhhStatus::kDetectedLegacyFallback &&
		       Settings::IsRespectDynamicHelmetHair();
	}

	std::uint32_t GetNegotiatedVersion() noexcept
	{
		return g_negotiatedVersion.load(std::memory_order_acquire);
	}

	const char* DhhStatusToString(DhhStatus a_status) noexcept
	{
		switch (a_status) {
		case DhhStatus::kNotInstalled:
			return "Not Installed";
		case DhhStatus::kDetectedLegacyFallback:
			return "Detected (Companion Mode)";
		case DhhStatus::kInteropActive:
			return "Interop Active";
		default:
			return "Unknown";
		}
	}

	const char* PolicyToString(HeadgearPolicy a_policy) noexcept
	{
		switch (a_policy) {
		case HeadgearPolicy::kNormal:
			return "Normal";
		case HeadgearPolicy::kHiddenUnderHeadgear:
			return "HiddenUnderHeadgear";
		case HeadgearPolicy::kInteropFitted:
			return "InteropFitted";
		case HeadgearPolicy::kDeferredToLegacyDHH:
			return "DeferredToLegacyDHH";
		case HeadgearPolicy::kDhhFitted:
			return "DhhCompanionFitted";
		default:
			return "Unknown";
		}
	}

	void CleanupActor(RE::FormID a_actorID)
	{
		if (a_actorID == 0) {
			return;
		}
		std::scoped_lock lock(g_interopMutex);
		g_actorInteropPoses.erase(a_actorID);
	}

	void ClearAll()
	{
		std::scoped_lock lock(g_interopMutex);
		g_actorInteropPoses.clear();
	}

	bool HasActorInteropPoses(RE::FormID a_actorID)
	{
		if (a_actorID == 0) {
			return false;
		}
		std::scoped_lock lock(g_interopMutex);
		const auto       it = g_actorInteropPoses.find(a_actorID);
		return it != g_actorInteropPoses.end() && !it->second.shapes.empty();
	}

	bool TryGetInteropPose(
		RE::FormID                   a_actorID,
		const RE::BSDynamicTriShape* a_shape,
		CachedInteropPose&           a_outPose)
	{
		if (a_actorID == 0 || !a_shape) {
			return false;
		}
		std::scoped_lock lock(g_interopMutex);
		const auto       actorIt = g_actorInteropPoses.find(a_actorID);
		if (actorIt == g_actorInteropPoses.end()) {
			return false;
		}
		const auto shapeIt = actorIt->second.shapes.find(a_shape);
		if (shapeIt == actorIt->second.shapes.end()) {
			return false;
		}
		a_outPose = shapeIt->second;
		return true;
	}

	void SendInteropClaim(
		RE::FormID                   a_actorID,
		const RE::BSDynamicTriShape* a_shape,
		std::uint32_t                a_vertexCount)
	{
		if (!g_interopActive.load(std::memory_order_acquire) || a_actorID == 0 || !a_shape) {
			return;
		}
		if (const auto* messaging = SKSE::GetMessagingInterface()) {
			DhhDshInterop::ActorInteropOwnershipPayload payload{};
			payload.actorFormID = a_actorID;
			payload.shapePtr = a_shape;
			payload.vertexCount = a_vertexCount;
			messaging->Dispatch(
				static_cast<std::uint32_t>(DhhDshInterop::MessageType::kActorInteropClaim),
				&payload,
				sizeof(payload),
				kDhhPluginName);
		}
	}

	void SendInteropRelease(
		RE::FormID                   a_actorID,
		const RE::BSDynamicTriShape* a_shape)
	{
		if (!g_interopActive.load(std::memory_order_acquire) || a_actorID == 0) {
			return;
		}
		if (const auto* messaging = SKSE::GetMessagingInterface()) {
			DhhDshInterop::ActorInteropOwnershipPayload payload{};
			payload.actorFormID = a_actorID;
			payload.shapePtr = a_shape;
			payload.vertexCount = 0;
			messaging->Dispatch(
				static_cast<std::uint32_t>(DhhDshInterop::MessageType::kActorInteropRelease),
				&payload,
				sizeof(payload),
				kDhhPluginName);
		}
	}

	void SendPoseResendRequest(RE::FormID a_actorID)
	{
		if (!g_interopActive.load(std::memory_order_acquire) || a_actorID == 0) {
			return;
		}
		if (const auto* messaging = SKSE::GetMessagingInterface()) {
			DhhDshInterop::ActorPoseResendPayload payload{};
			payload.actorFormID = a_actorID;
			messaging->Dispatch(
				static_cast<std::uint32_t>(DhhDshInterop::MessageType::kRequestActorPoseResend),
				&payload,
				sizeof(payload),
				kDhhPluginName);
		}
	}

	ActorHeadgearStatus QueryActorHeadgearStatus(RE::Actor* a_actor)
	{
		ActorHeadgearStatus result;
		if (!a_actor) {
			return result;
		}

		auto*                                        race = a_actor->GetRace();
		std::unordered_set<const RE::TESObjectARMO*> seen;

		constexpr std::array<Slot, 4> kHeadSlots{
			Slot::kHead,
			Slot::kHair,
			Slot::kLongHair,
			Slot::kCirclet
		};

		for (const auto slot : kHeadSlots) {
			auto* worn = a_actor->GetWornArmor(slot);
			if (!worn || !seen.insert(worn).second) {
				continue;
			}

			if (IsWigArmor(worn, race)) {
				result.wornWigArmors.push_back(worn);
				continue;
			}

			result.wornHeadArmors.push_back(worn);

			SlotMask combinedMask = worn->GetSlotMask();
			for (const auto* arma : worn->armorAddons) {
				if (arma && (!race || arma->IsValidRace(race))) {
					combinedMask.set(arma->GetSlotMask().get());
				}
			}

			const bool hasHead = combinedMask.any(Slot::kHead);
			const bool hasHairOrLong = combinedMask.any(Slot::kHair) || combinedMask.any(Slot::kLongHair);

			if (hasHead) {
				result.hasHeadSlot30 = true;
			}
			if (hasHairOrLong) {
				result.hasHairOrLongHairSlot = true;
				if (result.activeHeadgearFormID == 0) {
					result.activeHeadgearFormID = worn->GetFormID();
					const char* rawName = worn->GetName();
					result.activeHeadgearName = (rawName && rawName[0] != '\0') ? rawName : "<unnamed>";
				}
			}
		}

		if (const auto& biped = a_actor->GetBiped(false)) {
			for (std::uint32_t i = 0; i < RE::BIPED_OBJECTS::kEditorTotal; ++i) {
				auto* item = biped->objects[i].item;
				if (!item) {
					continue;
				}
				auto* armo = item->As<RE::TESObjectARMO>();
				if (!armo || seen.contains(armo)) {
					continue;
				}
				if (IsWigArmor(armo, race)) {
					seen.insert(armo);
					result.wornWigArmors.push_back(armo);
				}
			}
		}

		const DhhStatus dhhStatus = GetDhhStatus();

		// Stock Dynamic Helmet Hair: follow exactly what DHH decides for this actor.
		if (IsDhhCompanionMode()) {
			result.dhhCompanion = true;
			result.dhhView = DhhCompat::EvaluateActor(a_actor);
			const auto& view = result.dhhView;
			if (view.state != DhhCompat::DhhState::kNotHandled) {
				result.wornHeadArmors = view.wornHeadArmors;
				result.wornWigArmors = view.wornWigArmors;
				result.hasHeadSlot30 = view.hasHeadSlot30;
				result.hasHairOrLongHairSlot = view.hasHairOrLongHairSlot;
				if (view.activeHeadgear) {
					result.activeHeadgearFormID = view.activeHeadgear->GetFormID();
					const char* rawName = view.activeHeadgear->GetName();
					result.activeHeadgearName = (rawName && rawName[0] != '\0') ? rawName : "<unnamed>";
				}
				switch (view.state) {
				case DhhCompat::DhhState::kHidden:
					result.policy = HeadgearPolicy::kHiddenUnderHeadgear;
					break;
				case DhhCompat::DhhState::kFitted:
					result.policy = HeadgearPolicy::kDhhFitted;
					break;
				default:  // kNoHeadgear, kSuspended (DHH restored the hair and leaves it alone)
					result.policy = HeadgearPolicy::kNormal;
					break;
				}
				return result;
			}
			// DHH disabled (or not managing this NPC): behave as if DHH were absent.
		}

		if (result.hasHeadSlot30) {
			result.policy = HeadgearPolicy::kHiddenUnderHeadgear;
			return result;
		}

		if (!result.hasHairOrLongHairSlot) {
			result.policy = HeadgearPolicy::kNormal;
			return result;
		}

		if (dhhStatus == DhhStatus::kInteropActive && Settings::IsRespectDynamicHelmetHair()) {
			if (HasActorInteropPoses(a_actor->GetFormID())) {
				result.policy = HeadgearPolicy::kInteropFitted;
				return result;
			}
		}

		if (Settings::IsPauseUnderUnhandledHeadgear()) {
			result.policy = HeadgearPolicy::kHiddenUnderHeadgear;
		} else {
			result.policy = HeadgearPolicy::kNormal;
		}

		return result;
	}
}
