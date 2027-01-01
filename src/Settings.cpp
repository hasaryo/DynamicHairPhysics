#include "Settings.h"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <string>
#include <string_view>
#include <vector>

namespace DynamicHairPhysics::Settings
{
	namespace
	{
		// [General]
		constexpr bool         kDefaultEnabled = true;
		constexpr bool         kDefaultEnablePlayer = true;
		constexpr bool         kDefaultEnableNPCs = true;
		constexpr bool         kDefaultFollowersOnly = false;
		constexpr bool         kDefaultEnableFemaleNPCs = true;
		constexpr bool         kDefaultEnableMaleNPCs = true;
		constexpr float        kDefaultMaxNPCDistance = 2048.0f;
		constexpr float        kMinMaxNPCDistance = 20.0f;
		constexpr float        kMaxMaxNPCDistance = 16384.0f;
		constexpr std::int32_t kDefaultMaxSimulatedActors = 12;
		constexpr std::int32_t kMinMaxSimulatedActors = 1;
		constexpr std::int32_t kMaxMaxSimulatedActors = 64;
		constexpr bool         kDefaultEnableSMFMenu = true;
		constexpr bool         kDefaultDebugLogging = false;

		// [HairAnalysis]
		constexpr float kDefaultMinHangLength = 5.5f;
		constexpr float kMinMinHangLength = 1.0f;
		constexpr float kMaxMinHangLength = 25.0f;
		constexpr bool  kDefaultEnableShortHair = true;
		constexpr float kDefaultShortHairThreshold = 30.0f;
		constexpr float kMinShortHairThreshold = 10.0f;
		constexpr float kMaxShortHairThreshold = 60.0f;

		// [Physics]
		constexpr PhysicsMode  kDefaultPhysicsMode = PhysicsMode::kSmpLike;
		constexpr float        kDefaultGravity = 380.0f;
		constexpr float        kMinGravity = 0.0f;
		constexpr float        kMaxGravity = 1200.0f;
		constexpr float        kDefaultInertiaScale = 0.85f;
		constexpr float        kMinInertiaScale = 0.0f;
		constexpr float        kMaxInertiaScale = 2.0f;
		constexpr float        kDefaultDamping = 0.50f;
		constexpr float        kMinDamping = 0.0f;
		constexpr float        kMaxDamping = 1.0f;
		constexpr float        kDefaultStiffness = 0.55f;
		constexpr float        kMinStiffness = 0.0f;
		constexpr float        kMaxStiffness = 1.0f;
		constexpr float        kDefaultShortHairStiffness = 0.82f;
		constexpr float        kMinShortHairStiffness = 0.0f;
		constexpr float        kMaxShortHairStiffness = 1.0f;
		constexpr float        kDefaultShortHairMotion = 1.0f;
		constexpr float        kMinShortHairMotion = 0.0f;
		constexpr float        kMaxShortHairMotion = 2.0f;
		constexpr float        kDefaultBangMotion = 1.0f;
		constexpr float        kMinBangMotion = 0.0f;
		constexpr float        kMaxBangMotion = 2.0f;
		constexpr float        kDefaultIdleMotion = 1.0f;
		constexpr float        kMinIdleMotion = 0.0f;
		constexpr float        kMaxIdleMotion = 2.0f;
		constexpr float        kDefaultBundleStiffness = 0.50f;
		constexpr float        kMinBundleStiffness = 0.0f;
		constexpr float        kMaxBundleStiffness = 1.0f;
		constexpr std::int32_t kDefaultTressFxStrands = 1000;
		constexpr std::int32_t kMinTressFxStrands = 100;
		constexpr std::int32_t kMaxTressFxStrands = 5000;
		constexpr float        kDefaultBackHairDistance = 1.0f;
		constexpr float        kMinBackHairDistance = 0.0f;
		constexpr float        kMaxBackHairDistance = 1.0f;
		constexpr float        kDefaultCollisionMargin = 0.40f;
		constexpr float        kMinCollisionMargin = 0.0f;
		constexpr float        kMaxCollisionMargin = 2.0f;
		constexpr std::int32_t kDefaultSolverSubsteps = 4;
		constexpr std::int32_t kMinSolverSubsteps = 1;
		constexpr std::int32_t kMaxSolverSubsteps = 8;
		constexpr std::int32_t kDefaultSolverIterations = 4;
		constexpr std::int32_t kMinSolverIterations = 1;
		constexpr std::int32_t kMaxSolverIterations = 8;
		constexpr float        kDefaultSleepThreshold = 0.35f;
		constexpr float        kMinSleepThreshold = 0.0f;
		constexpr float        kMaxSleepThreshold = 5.0f;
		constexpr bool         kDefaultEnableCollisions = true;
		constexpr bool         kDefaultEnableMultiBoneComp = true;

		// [Compatibility]
		constexpr bool kDefaultRespectDynamicHelmetHair = true;
		constexpr bool kDefaultPauseUnderUnhandledHeadgear = true;

		constexpr const char* kIniPath = "Data/SKSE/Plugins/DynamicHairPhysics.ini";

		std::atomic<bool>         g_enabled{ kDefaultEnabled };
		std::atomic<bool>         g_enablePlayer{ kDefaultEnablePlayer };
		std::atomic<bool>         g_enableNPCs{ kDefaultEnableNPCs };
		std::atomic<bool>         g_followersOnly{ kDefaultFollowersOnly };
		std::atomic<bool>         g_enableFemaleNPCs{ kDefaultEnableFemaleNPCs };
		std::atomic<bool>         g_enableMaleNPCs{ kDefaultEnableMaleNPCs };
		std::atomic<float>        g_maxNPCDistance{ kDefaultMaxNPCDistance };
		std::atomic<std::int32_t> g_maxSimulatedActors{ kDefaultMaxSimulatedActors };
		std::atomic<bool>         g_enableSMFMenu{ kDefaultEnableSMFMenu };
		std::atomic<bool>         g_debugLogging{ kDefaultDebugLogging };

		std::atomic<float> g_minHangLength{ kDefaultMinHangLength };
		std::atomic<bool>  g_enableShortHair{ kDefaultEnableShortHair };
		std::atomic<float> g_shortHairThreshold{ kDefaultShortHairThreshold };

		std::atomic<PhysicsMode>  g_physicsMode{ kDefaultPhysicsMode };
		std::atomic<float>        g_gravity{ kDefaultGravity };
		std::atomic<float>        g_inertiaScale{ kDefaultInertiaScale };
		std::atomic<float>        g_damping{ kDefaultDamping };
		std::atomic<float>        g_stiffness{ kDefaultStiffness };
		std::atomic<float>        g_shortHairStiffness{ kDefaultShortHairStiffness };
		std::atomic<float>        g_shortHairMotion{ kDefaultShortHairMotion };
		std::atomic<float>        g_bangMotion{ kDefaultBangMotion };
		std::atomic<float>        g_idleMotion{ kDefaultIdleMotion };
		std::atomic<float>        g_bundleStiffness{ kDefaultBundleStiffness };
		std::atomic<std::int32_t> g_tressFxStrands{ kDefaultTressFxStrands };
		std::atomic<float>        g_backHairDistance{ kDefaultBackHairDistance };
		std::atomic<float>        g_collisionMargin{ kDefaultCollisionMargin };
		std::atomic<std::int32_t> g_solverSubsteps{ kDefaultSolverSubsteps };
		std::atomic<std::int32_t> g_solverIterations{ kDefaultSolverIterations };
		std::atomic<float>        g_sleepThreshold{ kDefaultSleepThreshold };
		std::atomic<bool>         g_enableCollisions{ kDefaultEnableCollisions };
		std::atomic<bool>         g_enableMultiBoneComp{ kDefaultEnableMultiBoneComp };

		std::atomic<bool> g_respectDynamicHelmetHair{ kDefaultRespectDynamicHelmetHair };
		std::atomic<bool> g_pauseUnderUnhandledHeadgear{ kDefaultPauseUnderUnhandledHeadgear };

		std::mutex               g_listMutex;
		std::vector<std::string> g_excludeHairTokens;

		std::string_view Trim(std::string_view a_sv) noexcept
		{
			constexpr std::string_view kWhitespace = " \t\r\n";
			const auto                 first = a_sv.find_first_not_of(kWhitespace);
			if (first == std::string_view::npos) {
				return {};
			}
			const auto last = a_sv.find_last_not_of(kWhitespace);
			return a_sv.substr(first, last - first + 1);
		}

		std::string ToLowerAscii(std::string_view a_sv)
		{
			std::string out(a_sv);
			for (char& ch : out) {
				ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
			}
			return out;
		}

		bool EqualsIgnoreCase(std::string_view a_lhs, std::string_view a_rhs) noexcept
		{
			if (a_lhs.size() != a_rhs.size()) {
				return false;
			}
			for (std::size_t i = 0; i < a_lhs.size(); ++i) {
				if (std::tolower(static_cast<unsigned char>(a_lhs[i])) !=
				    std::tolower(static_cast<unsigned char>(a_rhs[i]))) {
					return false;
				}
			}
			return true;
		}

		std::string_view StripComment(std::string_view a_line) noexcept
		{
			const auto semiPos = a_line.find(';');
			const auto hashPos = a_line.find('#');
			const auto cutPos = (std::min)(semiPos, hashPos);
			return (cutPos == std::string_view::npos) ? a_line : a_line.substr(0, cutPos);
		}

		bool TryParseBool(std::string_view a_val, bool& a_out) noexcept
		{
			if (EqualsIgnoreCase(a_val, "true") || a_val == "1" ||
			    EqualsIgnoreCase(a_val, "yes") || EqualsIgnoreCase(a_val, "on")) {
				a_out = true;
				return true;
			}
			if (EqualsIgnoreCase(a_val, "false") || a_val == "0" ||
			    EqualsIgnoreCase(a_val, "no") || EqualsIgnoreCase(a_val, "off")) {
				a_out = false;
				return true;
			}
			return false;
		}

		void ParseClampedFloatSetting(
			std::string_view a_val,
			const char*      a_keyName,
			std::size_t      a_lineNum,
			float            a_minVal,
			float            a_maxVal,
			float&           a_inOutTarget)
		{
			try {
				std::size_t idx = 0;
				const float parsed = std::stof(std::string(a_val), &idx);
				if (idx == a_val.size() && std::isfinite(parsed)) {
					if (parsed < a_minVal || parsed > a_maxVal) {
						const float clamped = std::clamp(parsed, a_minVal, a_maxVal);
						logs::warn(
							"INI line {}: {}={} out of range [{:.2f}, {:.2f}]; clamped to {:.2f}",
							a_lineNum,
							a_keyName,
							parsed,
							a_minVal,
							a_maxVal,
							clamped);
						a_inOutTarget = clamped;
					} else {
						a_inOutTarget = parsed;
					}
				} else {
					logs::warn("INI line {}: invalid {} value '{}'; keeping {:.2f}", a_lineNum, a_keyName, a_val, a_inOutTarget);
				}
			} catch (...) {
				logs::warn("INI line {}: failed to parse {} '{}'; keeping {:.2f}", a_lineNum, a_keyName, a_val, a_inOutTarget);
			}
		}

		void ParseClampedIntSetting(
			std::string_view a_val,
			const char*      a_keyName,
			std::size_t      a_lineNum,
			std::int32_t     a_minVal,
			std::int32_t     a_maxVal,
			std::int32_t&    a_inOutTarget)
		{
			try {
				std::size_t        idx = 0;
				const std::int32_t parsed = std::stoi(std::string(a_val), &idx);
				if (idx == a_val.size()) {
					if (parsed < a_minVal || parsed > a_maxVal) {
						const std::int32_t clamped = std::clamp(parsed, a_minVal, a_maxVal);
						logs::warn(
							"INI line {}: {}={} out of range [{}, {}]; clamped to {}",
							a_lineNum,
							a_keyName,
							parsed,
							a_minVal,
							a_maxVal,
							clamped);
						a_inOutTarget = clamped;
					} else {
						a_inOutTarget = parsed;
					}
				} else {
					logs::warn("INI line {}: invalid {} value '{}'; keeping {}", a_lineNum, a_keyName, a_val, a_inOutTarget);
				}
			} catch (...) {
				logs::warn("INI line {}: failed to parse {} '{}'; keeping {}", a_lineNum, a_keyName, a_val, a_inOutTarget);
			}
		}

		std::vector<std::string> ParseCommaList(std::string_view a_val)
		{
			std::vector<std::string> tokens;
			std::size_t              start = 0;
			while (start <= a_val.size()) {
				const auto comma = a_val.find(',', start);
				const auto part = (comma == std::string_view::npos)
				                      ? a_val.substr(start)
				                      : a_val.substr(start, comma - start);
				const auto trimmed = Trim(part);
				if (!trimmed.empty()) {
					tokens.push_back(ToLowerAscii(trimmed));
				}
				if (comma == std::string_view::npos) {
					break;
				}
				start = comma + 1;
			}
			return tokens;
		}

		const char* PhysicsModeName(PhysicsMode a_mode) { return a_mode == PhysicsMode::kTressFx ? "TressFX" : "SMP"; }

		std::string JoinCommaList(const std::vector<std::string>& a_tokens)
		{
			std::string out;
			for (std::size_t i = 0; i < a_tokens.size(); ++i) {
				if (i > 0) {
					out += ", ";
				}
				out += a_tokens[i];
			}
			return out;
		}
	}

	void Load()
	{
		bool         enabled = kDefaultEnabled;
		bool         enablePlayer = kDefaultEnablePlayer;
		bool         enableNPCs = kDefaultEnableNPCs;
		bool         followersOnly = kDefaultFollowersOnly;
		bool         enableFemaleNPCs = kDefaultEnableFemaleNPCs;
		bool         enableMaleNPCs = kDefaultEnableMaleNPCs;
		float        maxNPCDistance = kDefaultMaxNPCDistance;
		std::int32_t maxSimulatedActors = kDefaultMaxSimulatedActors;
		bool         enableSMFMenu = kDefaultEnableSMFMenu;
		bool         debugLogging = kDefaultDebugLogging;

		float                    minHangLength = kDefaultMinHangLength;
		bool                     enableShortHair = kDefaultEnableShortHair;
		float                    shortHairThreshold = kDefaultShortHairThreshold;
		std::vector<std::string> excludeTokens;

		PhysicsMode  physicsMode = kDefaultPhysicsMode;
		float        gravity = kDefaultGravity;
		float        inertiaScale = kDefaultInertiaScale;
		float        damping = kDefaultDamping;
		float        stiffness = kDefaultStiffness;
		float        shortHairStiffness = kDefaultShortHairStiffness;
		float        shortHairMotion = kDefaultShortHairMotion;
		float        bangMotion = kDefaultBangMotion;
		float        idleMotion = kDefaultIdleMotion;
		float        bundleStiffness = kDefaultBundleStiffness;
		std::int32_t tressFxStrands = kDefaultTressFxStrands;
		float        backHairDistance = kDefaultBackHairDistance;
		float        collisionMargin = kDefaultCollisionMargin;
		std::int32_t solverSubsteps = kDefaultSolverSubsteps;
		std::int32_t solverIterations = kDefaultSolverIterations;
		float        sleepThreshold = kDefaultSleepThreshold;
		bool         enableCollisions = kDefaultEnableCollisions;
		bool         enableMultiBoneComp = kDefaultEnableMultiBoneComp;

		bool respectDHH = kDefaultRespectDynamicHelmetHair;
		bool pauseUnderUnhandled = kDefaultPauseUnderUnhandledHeadgear;

		std::ifstream file(kIniPath);
		if (!file.is_open()) {
			g_enabled.store(enabled, std::memory_order_release);
			g_enablePlayer.store(enablePlayer, std::memory_order_release);
			g_enableNPCs.store(enableNPCs, std::memory_order_release);
			g_followersOnly.store(followersOnly, std::memory_order_release);
			g_enableFemaleNPCs.store(enableFemaleNPCs, std::memory_order_release);
			g_enableMaleNPCs.store(enableMaleNPCs, std::memory_order_release);
			g_maxNPCDistance.store(maxNPCDistance, std::memory_order_release);
			g_maxSimulatedActors.store(maxSimulatedActors, std::memory_order_release);
			g_enableSMFMenu.store(enableSMFMenu, std::memory_order_release);
			g_debugLogging.store(debugLogging, std::memory_order_release);
			g_minHangLength.store(minHangLength, std::memory_order_release);
			g_enableShortHair.store(enableShortHair, std::memory_order_release);
			g_shortHairThreshold.store(shortHairThreshold, std::memory_order_release);
			g_physicsMode.store(physicsMode, std::memory_order_release);
			g_gravity.store(gravity, std::memory_order_release);
			g_inertiaScale.store(inertiaScale, std::memory_order_release);
			g_damping.store(damping, std::memory_order_release);
			g_stiffness.store(stiffness, std::memory_order_release);
			g_shortHairStiffness.store(shortHairStiffness, std::memory_order_release);
			g_shortHairMotion.store(shortHairMotion, std::memory_order_release);
			g_bangMotion.store(bangMotion, std::memory_order_release);
			g_idleMotion.store(idleMotion, std::memory_order_release);
			g_bundleStiffness.store(bundleStiffness, std::memory_order_release);
			g_tressFxStrands.store(tressFxStrands, std::memory_order_release);
			g_backHairDistance.store(backHairDistance, std::memory_order_release);
			g_collisionMargin.store(collisionMargin, std::memory_order_release);
			g_solverSubsteps.store(solverSubsteps, std::memory_order_release);
			g_solverIterations.store(solverIterations, std::memory_order_release);
			g_sleepThreshold.store(sleepThreshold, std::memory_order_release);
			g_enableCollisions.store(enableCollisions, std::memory_order_release);
			g_enableMultiBoneComp.store(enableMultiBoneComp, std::memory_order_release);
			g_respectDynamicHelmetHair.store(respectDHH, std::memory_order_release);
			g_pauseUnderUnhandledHeadgear.store(pauseUnderUnhandled, std::memory_order_release);
			{
				std::scoped_lock lock(g_listMutex);
				g_excludeHairTokens.clear();
			}
			logs::info("INI not found at '{}'; using defaults (bDebugLogging={})", kIniPath, debugLogging);
			return;
		}

		std::string currentSection;
		std::string rawLine;
		std::size_t lineNum = 0;

		while (std::getline(file, rawLine)) {
			++lineNum;
			std::string_view line(rawLine);

			if (lineNum == 1 && line.size() >= 3 &&
			    static_cast<unsigned char>(line[0]) == 0xEF &&
			    static_cast<unsigned char>(line[1]) == 0xBB &&
			    static_cast<unsigned char>(line[2]) == 0xBF) {
				line.remove_prefix(3);
			}

			line = Trim(StripComment(line));
			if (line.empty()) {
				continue;
			}

			if (line.front() == '[' && line.back() == ']') {
				currentSection = ToLowerAscii(Trim(line.substr(1, line.size() - 2)));
				continue;
			}

			const auto eqPos = line.find('=');
			if (eqPos == std::string_view::npos) {
				continue;
			}

			const auto key = ToLowerAscii(Trim(line.substr(0, eqPos)));
			const auto val = Trim(line.substr(eqPos + 1));

			auto parseBool = [&](bool& target, const char* name) {
				bool parsed = false;
				if (TryParseBool(val, parsed)) {
					target = parsed;
				} else {
					logs::warn("INI line {}: invalid {} value '{}'; keeping {}", lineNum, name, val, target);
				}
			};

			if (currentSection == "general") {
				if (key == "benabled") {
					parseBool(enabled, "bEnabled");
				} else if (key == "benableplayer") {
					parseBool(enablePlayer, "bEnablePlayer");
				} else if (key == "benablenpcs") {
					parseBool(enableNPCs, "bEnableNPCs");
				} else if (key == "bfollowersonly") {
					parseBool(followersOnly, "bFollowersOnly");
				} else if (key == "benablefemalenpcs") {
					parseBool(enableFemaleNPCs, "bEnableFemaleNPCs");
				} else if (key == "benablemalenpcs") {
					parseBool(enableMaleNPCs, "bEnableMaleNPCs");
				} else if (key == "fmaxnpcdistance") {
					ParseClampedFloatSetting(val, "fMaxNPCDistance", lineNum, kMinMaxNPCDistance, kMaxMaxNPCDistance, maxNPCDistance);
				} else if (key == "imaxsimulatedactors") {
					ParseClampedIntSetting(val, "iMaxSimulatedActors", lineNum, kMinMaxSimulatedActors, kMaxMaxSimulatedActors, maxSimulatedActors);
				} else if (key == "benablesmfmenu") {
					parseBool(enableSMFMenu, "bEnableSMFMenu");
				} else if (key == "bdebuglogging") {
					parseBool(debugLogging, "bDebugLogging");
				}
			} else if (currentSection == "hairanalysis") {
				if (key == "fminhanglength") {
					ParseClampedFloatSetting(val, "fMinHangLength", lineNum, kMinMinHangLength, kMaxMinHangLength, minHangLength);
				} else if (key == "benableshorthair") {
					parseBool(enableShortHair, "bEnableShortHair");
				} else if (key == "fshorthairthreshold") {
					ParseClampedFloatSetting(val, "fShortHairThreshold", lineNum, kMinShortHairThreshold, kMaxShortHairThreshold, shortHairThreshold);
				} else if (key == "sexcludehairtokens") {
					excludeTokens = ParseCommaList(val);
				}
			} else if (currentSection == "physics") {
				if (key == "sphysicsmode") {
					if (const auto mode = ToLowerAscii(val); mode == "tressfx") {
						physicsMode = PhysicsMode::kTressFx;
					} else if (mode == "smp") {
						physicsMode = PhysicsMode::kSmpLike;
					} else {
						logs::warn("INI line {}: sPhysicsMode is '{}'; it takes SMP or TressFX. Keeping SMP", lineNum, val);
					}
				} else if (key == "fgravity") {
					ParseClampedFloatSetting(val, "fGravity", lineNum, kMinGravity, kMaxGravity, gravity);
				} else if (key == "finertiascale") {
					ParseClampedFloatSetting(val, "fInertiaScale", lineNum, kMinInertiaScale, kMaxInertiaScale, inertiaScale);
				} else if (key == "fdamping") {
					ParseClampedFloatSetting(val, "fDamping", lineNum, kMinDamping, kMaxDamping, damping);
				} else if (key == "fstiffness") {
					ParseClampedFloatSetting(val, "fStiffness", lineNum, kMinStiffness, kMaxStiffness, stiffness);
				} else if (key == "fshorthairstiffness") {
					ParseClampedFloatSetting(val, "fShortHairStiffness", lineNum, kMinShortHairStiffness, kMaxShortHairStiffness, shortHairStiffness);
				} else if (key == "fshorthairmotion") {
					ParseClampedFloatSetting(val, "fShortHairMotion", lineNum, kMinShortHairMotion, kMaxShortHairMotion, shortHairMotion);
				} else if (key == "fbangmotion") {
					ParseClampedFloatSetting(val, "fBangMotion", lineNum, kMinBangMotion, kMaxBangMotion, bangMotion);
				} else if (key == "fidlemotion") {
					ParseClampedFloatSetting(val, "fIdleMotion", lineNum, kMinIdleMotion, kMaxIdleMotion, idleMotion);
				} else if (key == "fbundlestiffness") {
					ParseClampedFloatSetting(val, "fBundleStiffness", lineNum, kMinBundleStiffness, kMaxBundleStiffness, bundleStiffness);
				} else if (key == "itressfxstrands") {
					ParseClampedIntSetting(val, "iTressFxStrands", lineNum, kMinTressFxStrands, kMaxTressFxStrands, tressFxStrands);
				} else if (key == "fbackhairdistance") {
					ParseClampedFloatSetting(val, "fBackHairDistance", lineNum, kMinBackHairDistance, kMaxBackHairDistance, backHairDistance);
				} else if (key == "fcollisionmargin") {
					ParseClampedFloatSetting(val, "fCollisionMargin", lineNum, kMinCollisionMargin, kMaxCollisionMargin, collisionMargin);
				} else if (key == "isolversubsteps") {
					ParseClampedIntSetting(val, "iSolverSubsteps", lineNum, kMinSolverSubsteps, kMaxSolverSubsteps, solverSubsteps);
				} else if (key == "isolveriterations") {
					ParseClampedIntSetting(val, "iSolverIterations", lineNum, kMinSolverIterations, kMaxSolverIterations, solverIterations);
				} else if (key == "fsleepthreshold") {
					ParseClampedFloatSetting(val, "fSleepThreshold", lineNum, kMinSleepThreshold, kMaxSleepThreshold, sleepThreshold);
				} else if (key == "benablecollisions") {
					parseBool(enableCollisions, "bEnableCollisions");
				} else if (key == "benablemultibonecomp") {
					parseBool(enableMultiBoneComp, "bEnableMultiBoneComp");
				}
			} else if (currentSection == "compatibility") {
				if (key == "brespectdynamichelmethair") {
					parseBool(respectDHH, "bRespectDynamicHelmetHair");
				} else if (key == "bpauseunderunhandledheadgear") {
					parseBool(pauseUnderUnhandled, "bPauseUnderUnhandledHeadgear");
				}
			}
		}

		g_enabled.store(enabled, std::memory_order_release);
		g_enablePlayer.store(enablePlayer, std::memory_order_release);
		g_enableNPCs.store(enableNPCs, std::memory_order_release);
		g_followersOnly.store(followersOnly, std::memory_order_release);
		g_enableFemaleNPCs.store(enableFemaleNPCs, std::memory_order_release);
		g_enableMaleNPCs.store(enableMaleNPCs, std::memory_order_release);
		g_maxNPCDistance.store(maxNPCDistance, std::memory_order_release);
		g_maxSimulatedActors.store(maxSimulatedActors, std::memory_order_release);
		g_enableSMFMenu.store(enableSMFMenu, std::memory_order_release);
		g_debugLogging.store(debugLogging, std::memory_order_release);

		g_minHangLength.store(minHangLength, std::memory_order_release);
		g_enableShortHair.store(enableShortHair, std::memory_order_release);
		g_shortHairThreshold.store(shortHairThreshold, std::memory_order_release);

		g_physicsMode.store(physicsMode, std::memory_order_release);
		g_gravity.store(gravity, std::memory_order_release);
		g_inertiaScale.store(inertiaScale, std::memory_order_release);
		g_damping.store(damping, std::memory_order_release);
		g_stiffness.store(stiffness, std::memory_order_release);
		g_shortHairStiffness.store(shortHairStiffness, std::memory_order_release);
		g_shortHairMotion.store(shortHairMotion, std::memory_order_release);
		g_bangMotion.store(bangMotion, std::memory_order_release);
		g_idleMotion.store(idleMotion, std::memory_order_release);
		g_bundleStiffness.store(bundleStiffness, std::memory_order_release);
		g_tressFxStrands.store(tressFxStrands, std::memory_order_release);
		g_backHairDistance.store(backHairDistance, std::memory_order_release);
		g_collisionMargin.store(collisionMargin, std::memory_order_release);
		g_solverSubsteps.store(solverSubsteps, std::memory_order_release);
		g_solverIterations.store(solverIterations, std::memory_order_release);
		g_sleepThreshold.store(sleepThreshold, std::memory_order_release);
		g_enableCollisions.store(enableCollisions, std::memory_order_release);
		g_enableMultiBoneComp.store(enableMultiBoneComp, std::memory_order_release);

		g_respectDynamicHelmetHair.store(respectDHH, std::memory_order_release);
		g_pauseUnderUnhandledHeadgear.store(pauseUnderUnhandled, std::memory_order_release);

		std::size_t excludeCount = 0;
		{
			std::scoped_lock lock(g_listMutex);
			g_excludeHairTokens = std::move(excludeTokens);
			excludeCount = g_excludeHairTokens.size();
		}

		logs::info(
			"Loaded settings from '{}' (bEnabled={}, bEnablePlayer={}, bEnableNPCs={}, bFollowersOnly={}, bEnableFemaleNPCs={}, bEnableMaleNPCs={}, fMaxNPCDistance={:.0f}, iMaxSimulatedActors={}, fMinHangLength={:.1f}, bEnableShortHair={}, fShortHairThreshold={:.1f}, fShortHairMotion={:.2f}, fBangMotion={:.2f}, fIdleMotion={:.2f}, fBackHairDistance={:.2f}, fCollisionMargin={:.2f}, excludeTokens={}, bRespectDHH={}, bDebugLogging={}, sPhysicsMode={}, iTressFxStrands={})",
			kIniPath,
			enabled,
			enablePlayer,
			enableNPCs,
			followersOnly,
			enableFemaleNPCs,
			enableMaleNPCs,
			maxNPCDistance,
			maxSimulatedActors,
			minHangLength,
			enableShortHair,
			shortHairThreshold,
			shortHairMotion,
			bangMotion,
			idleMotion,
			backHairDistance,
			collisionMargin,
			excludeCount,
			respectDHH,
			debugLogging,
			PhysicsModeName(physicsMode),
			tressFxStrands);
	}

	bool Save()
	{
		std::error_code ec;
		const auto      parentDir = std::filesystem::path(kIniPath).parent_path();
		if (!parentDir.empty()) {
			std::filesystem::create_directories(parentDir, ec);
		}

		std::ofstream out(kIniPath, std::ios::trunc);
		if (!out.is_open()) {
			logs::warn("Failed to open '{}' for writing", kIniPath);
			return false;
		}

		const auto bStr = [](bool a_b) { return a_b ? "true" : "false"; };

		out << "[General]\n";
		out << "; Master enable switch for Dynamic Hair Physics\n";
		out << "bEnabled = " << bStr(IsEnabled()) << "\n";
		out << "bEnablePlayer = " << bStr(IsEnablePlayer()) << "\n";
		out << "bEnableNPCs = " << bStr(IsEnableNPCs()) << "\n";
		out << "bFollowersOnly = " << bStr(IsFollowersOnly()) << "\n";
		out << "bEnableFemaleNPCs = " << bStr(IsEnableFemaleNPCs()) << "\n";
		out << "bEnableMaleNPCs = " << bStr(IsEnableMaleNPCs()) << "\n";
		out << "fMaxNPCDistance = " << GetMaxNPCDistance() << "\n";
		out << "iMaxSimulatedActors = " << GetMaxSimulatedActors() << "\n";
		out << "bEnableSMFMenu = " << bStr(IsEnableSMFMenu()) << "\n";
		out << "bDebugLogging = " << bStr(IsDebugLogging()) << "\n\n";

		out << "[HairAnalysis]\n";
		out << "; Minimum rough hang length in head-space units to receive physics\n";
		out << "fMinHangLength = " << GetMinHangLength() << "\n";
		out << "bEnableShortHair = " << bStr(IsEnableShortHair()) << "\n";
		out << "fShortHairThreshold = " << GetShortHairThreshold() << "\n";
		out << "sExcludeHairTokens = " << GetExcludeHairTokensString() << "\n\n";

		out << "[Physics]\n";
		out << "; SMP or TressFX; TressFX needs the mod StrandHair - TressFX Hair Engine\n";
		out << "sPhysicsMode = " << PhysicsModeName(GetPhysicsMode()) << "\n";
		out << "iTressFxStrands = " << GetTressFxStrands() << "\n";
		out << "fGravity = " << GetGravity() << "\n";
		out << "fInertiaScale = " << GetInertiaScale() << "\n";
		out << "fDamping = " << GetDamping() << "\n";
		out << "fStiffness = " << GetStiffness() << "\n";
		out << "fShortHairStiffness = " << GetShortHairStiffness() << "\n";
		out << "fShortHairMotion = " << GetShortHairMotion() << "\n";
		out << "fBangMotion = " << GetBangMotion() << "\n";
		out << "fIdleMotion = " << GetIdleMotion() << "\n";
		out << "fBundleStiffness = " << GetBundleStiffness() << "\n";
		out << "fBackHairDistance = " << GetBackHairDistance() << "\n";
		out << "fCollisionMargin = " << GetCollisionMargin() << "\n";
		out << "iSolverSubsteps = " << GetSolverSubsteps() << "\n";
		out << "iSolverIterations = " << GetSolverIterations() << "\n";
		out << "fSleepThreshold = " << GetSleepThreshold() << "\n";
		out << "bEnableCollisions = " << bStr(IsEnableCollisions()) << "\n";
		out << "bEnableMultiBoneComp = " << bStr(IsEnableMultiBoneComp()) << "\n\n";

		out << "[Compatibility]\n";
		out << "bRespectDynamicHelmetHair = " << bStr(IsRespectDynamicHelmetHair()) << "\n";
		out << "bPauseUnderUnhandledHeadgear = " << bStr(IsPauseUnderUnhandledHeadgear()) << "\n";

		out.flush();
		return out.good();
	}

	void ResetToDefaults()
	{
		g_enabled.store(kDefaultEnabled, std::memory_order_release);
		g_enablePlayer.store(kDefaultEnablePlayer, std::memory_order_release);
		g_enableNPCs.store(kDefaultEnableNPCs, std::memory_order_release);
		g_followersOnly.store(kDefaultFollowersOnly, std::memory_order_release);
		g_enableFemaleNPCs.store(kDefaultEnableFemaleNPCs, std::memory_order_release);
		g_enableMaleNPCs.store(kDefaultEnableMaleNPCs, std::memory_order_release);
		g_maxNPCDistance.store(kDefaultMaxNPCDistance, std::memory_order_release);
		g_maxSimulatedActors.store(kDefaultMaxSimulatedActors, std::memory_order_release);
		g_enableSMFMenu.store(kDefaultEnableSMFMenu, std::memory_order_release);
		g_debugLogging.store(kDefaultDebugLogging, std::memory_order_release);

		g_minHangLength.store(kDefaultMinHangLength, std::memory_order_release);
		g_enableShortHair.store(kDefaultEnableShortHair, std::memory_order_release);
		g_shortHairThreshold.store(kDefaultShortHairThreshold, std::memory_order_release);
		{
			std::scoped_lock lock(g_listMutex);
			g_excludeHairTokens.clear();
		}

		g_physicsMode.store(kDefaultPhysicsMode, std::memory_order_release);
		g_gravity.store(kDefaultGravity, std::memory_order_release);
		g_inertiaScale.store(kDefaultInertiaScale, std::memory_order_release);
		g_damping.store(kDefaultDamping, std::memory_order_release);
		g_stiffness.store(kDefaultStiffness, std::memory_order_release);
		g_shortHairStiffness.store(kDefaultShortHairStiffness, std::memory_order_release);
		g_shortHairMotion.store(kDefaultShortHairMotion, std::memory_order_release);
		g_bangMotion.store(kDefaultBangMotion, std::memory_order_release);
		g_idleMotion.store(kDefaultIdleMotion, std::memory_order_release);
		g_bundleStiffness.store(kDefaultBundleStiffness, std::memory_order_release);
		g_tressFxStrands.store(kDefaultTressFxStrands, std::memory_order_release);
		g_backHairDistance.store(kDefaultBackHairDistance, std::memory_order_release);
		g_collisionMargin.store(kDefaultCollisionMargin, std::memory_order_release);
		g_solverSubsteps.store(kDefaultSolverSubsteps, std::memory_order_release);
		g_solverIterations.store(kDefaultSolverIterations, std::memory_order_release);
		g_sleepThreshold.store(kDefaultSleepThreshold, std::memory_order_release);
		g_enableCollisions.store(kDefaultEnableCollisions, std::memory_order_release);
		g_enableMultiBoneComp.store(kDefaultEnableMultiBoneComp, std::memory_order_release);

		g_respectDynamicHelmetHair.store(kDefaultRespectDynamicHelmetHair, std::memory_order_release);
		g_pauseUnderUnhandledHeadgear.store(kDefaultPauseUnderUnhandledHeadgear, std::memory_order_release);
	}

	bool IsEnabled() noexcept { return g_enabled.load(std::memory_order_acquire); }
	void SetEnabled(bool a_enabled) noexcept { g_enabled.store(a_enabled, std::memory_order_release); }

	bool IsEnablePlayer() noexcept { return g_enablePlayer.load(std::memory_order_acquire); }
	void SetEnablePlayer(bool a_enabled) noexcept { g_enablePlayer.store(a_enabled, std::memory_order_release); }

	bool IsEnableNPCs() noexcept { return g_enableNPCs.load(std::memory_order_acquire); }
	void SetEnableNPCs(bool a_enabled) noexcept { g_enableNPCs.store(a_enabled, std::memory_order_release); }

	bool IsFollowersOnly() noexcept { return g_followersOnly.load(std::memory_order_acquire); }
	void SetFollowersOnly(bool a_followersOnly) noexcept { g_followersOnly.store(a_followersOnly, std::memory_order_release); }

	bool IsEnableFemaleNPCs() noexcept { return g_enableFemaleNPCs.load(std::memory_order_acquire); }
	void SetEnableFemaleNPCs(bool a_enabled) noexcept { g_enableFemaleNPCs.store(a_enabled, std::memory_order_release); }

	bool IsEnableMaleNPCs() noexcept { return g_enableMaleNPCs.load(std::memory_order_acquire); }
	void SetEnableMaleNPCs(bool a_enabled) noexcept { g_enableMaleNPCs.store(a_enabled, std::memory_order_release); }

	float GetMaxNPCDistance() noexcept { return g_maxNPCDistance.load(std::memory_order_acquire); }
	void  SetMaxNPCDistance(float a_value) noexcept { g_maxNPCDistance.store(std::clamp(a_value, kMinMaxNPCDistance, kMaxMaxNPCDistance), std::memory_order_release); }

	std::int32_t GetMaxSimulatedActors() noexcept { return g_maxSimulatedActors.load(std::memory_order_acquire); }
	void         SetMaxSimulatedActors(std::int32_t a_value) noexcept { g_maxSimulatedActors.store(std::clamp(a_value, kMinMaxSimulatedActors, kMaxMaxSimulatedActors), std::memory_order_release); }

	bool IsEnableSMFMenu() noexcept { return g_enableSMFMenu.load(std::memory_order_acquire); }
	void SetEnableSMFMenu(bool a_enabled) noexcept { g_enableSMFMenu.store(a_enabled, std::memory_order_release); }

	bool IsDebugLogging() noexcept { return g_debugLogging.load(std::memory_order_acquire); }
	void SetDebugLogging(bool a_enabled) noexcept { g_debugLogging.store(a_enabled, std::memory_order_release); }

	float GetMinHangLength() noexcept { return g_minHangLength.load(std::memory_order_acquire); }
	void  SetMinHangLength(float a_value) noexcept { g_minHangLength.store(std::clamp(a_value, kMinMinHangLength, kMaxMinHangLength), std::memory_order_release); }

	bool IsEnableShortHair() noexcept { return g_enableShortHair.load(std::memory_order_acquire); }
	void SetEnableShortHair(bool a_enabled) noexcept { g_enableShortHair.store(a_enabled, std::memory_order_release); }

	float GetShortHairThreshold() noexcept { return g_shortHairThreshold.load(std::memory_order_acquire); }
	void  SetShortHairThreshold(float a_value) noexcept { g_shortHairThreshold.store(std::clamp(a_value, kMinShortHairThreshold, kMaxShortHairThreshold), std::memory_order_release); }

	std::string GetExcludeHairTokensString()
	{
		std::scoped_lock lock(g_listMutex);
		return JoinCommaList(g_excludeHairTokens);
	}

	void SetExcludeHairTokensString(std::string_view a_csv)
	{
		auto parsed = ParseCommaList(a_csv);
		{
			std::scoped_lock lock(g_listMutex);
			g_excludeHairTokens = std::move(parsed);
		}
	}

	bool MatchesExcludeHairToken(std::string_view a_shapeName)
	{
		if (a_shapeName.empty()) {
			return false;
		}
		std::scoped_lock lock(g_listMutex);
		if (g_excludeHairTokens.empty()) {
			return false;
		}
		const std::string lower = ToLowerAscii(a_shapeName);
		for (const auto& token : g_excludeHairTokens) {
			if (!token.empty() && lower.find(token) != std::string::npos) {
				return true;
			}
		}
		return false;
	}

	float GetGravity() noexcept { return g_gravity.load(std::memory_order_acquire); }
	void  SetGravity(float a_value) noexcept { g_gravity.store(std::clamp(a_value, kMinGravity, kMaxGravity), std::memory_order_release); }

	float GetInertiaScale() noexcept { return g_inertiaScale.load(std::memory_order_acquire); }
	void  SetInertiaScale(float a_value) noexcept { g_inertiaScale.store(std::clamp(a_value, kMinInertiaScale, kMaxInertiaScale), std::memory_order_release); }

	float GetDamping() noexcept { return g_damping.load(std::memory_order_acquire); }
	void  SetDamping(float a_value) noexcept { g_damping.store(std::clamp(a_value, kMinDamping, kMaxDamping), std::memory_order_release); }

	float GetStiffness() noexcept { return g_stiffness.load(std::memory_order_acquire); }
	void  SetStiffness(float a_value) noexcept { g_stiffness.store(std::clamp(a_value, kMinStiffness, kMaxStiffness), std::memory_order_release); }

	float GetShortHairStiffness() noexcept { return g_shortHairStiffness.load(std::memory_order_acquire); }
	void  SetShortHairStiffness(float a_value) noexcept { g_shortHairStiffness.store(std::clamp(a_value, kMinShortHairStiffness, kMaxShortHairStiffness), std::memory_order_release); }

	float GetShortHairMotion() noexcept { return g_shortHairMotion.load(std::memory_order_acquire); }
	void  SetShortHairMotion(float a_value) noexcept { g_shortHairMotion.store(std::clamp(a_value, kMinShortHairMotion, kMaxShortHairMotion), std::memory_order_release); }

	PhysicsMode GetPhysicsMode() noexcept { return g_physicsMode.load(std::memory_order_acquire); }
	void        SetPhysicsMode(PhysicsMode a_mode) noexcept { g_physicsMode.store(a_mode, std::memory_order_release); }

	float GetBangMotion() noexcept { return g_bangMotion.load(std::memory_order_acquire); }
	void  SetBangMotion(float a_value) noexcept { g_bangMotion.store(std::clamp(a_value, kMinBangMotion, kMaxBangMotion), std::memory_order_release); }

	float GetIdleMotion() noexcept { return g_idleMotion.load(std::memory_order_acquire); }
	void  SetIdleMotion(float a_value) noexcept { g_idleMotion.store(std::clamp(a_value, kMinIdleMotion, kMaxIdleMotion), std::memory_order_release); }

	float GetBundleStiffness() noexcept { return g_bundleStiffness.load(std::memory_order_acquire); }
	void  SetBundleStiffness(float a_value) noexcept { g_bundleStiffness.store(std::clamp(a_value, kMinBundleStiffness, kMaxBundleStiffness), std::memory_order_release); }

	std::int32_t GetTressFxStrands() noexcept { return g_tressFxStrands.load(std::memory_order_acquire); }
	void         SetTressFxStrands(std::int32_t a_value) noexcept { g_tressFxStrands.store(std::clamp(a_value, kMinTressFxStrands, kMaxTressFxStrands), std::memory_order_release); }

	float GetBackHairDistance() noexcept { return g_backHairDistance.load(std::memory_order_acquire); }
	void  SetBackHairDistance(float a_value) noexcept { g_backHairDistance.store(std::clamp(a_value, kMinBackHairDistance, kMaxBackHairDistance), std::memory_order_release); }

	float GetCollisionMargin() noexcept { return g_collisionMargin.load(std::memory_order_acquire); }
	void  SetCollisionMargin(float a_value) noexcept { g_collisionMargin.store(std::clamp(a_value, kMinCollisionMargin, kMaxCollisionMargin), std::memory_order_release); }

	std::int32_t GetSolverSubsteps() noexcept { return g_solverSubsteps.load(std::memory_order_acquire); }
	void         SetSolverSubsteps(std::int32_t a_value) noexcept { g_solverSubsteps.store(std::clamp(a_value, kMinSolverSubsteps, kMaxSolverSubsteps), std::memory_order_release); }

	std::int32_t GetSolverIterations() noexcept { return g_solverIterations.load(std::memory_order_acquire); }
	void         SetSolverIterations(std::int32_t a_value) noexcept { g_solverIterations.store(std::clamp(a_value, kMinSolverIterations, kMaxSolverIterations), std::memory_order_release); }

	float GetSleepThreshold() noexcept { return g_sleepThreshold.load(std::memory_order_acquire); }
	void  SetSleepThreshold(float a_value) noexcept { g_sleepThreshold.store(std::clamp(a_value, kMinSleepThreshold, kMaxSleepThreshold), std::memory_order_release); }

	bool IsEnableCollisions() noexcept { return g_enableCollisions.load(std::memory_order_acquire); }
	void SetEnableCollisions(bool a_enabled) noexcept { g_enableCollisions.store(a_enabled, std::memory_order_release); }

	bool IsEnableMultiBoneComp() noexcept { return g_enableMultiBoneComp.load(std::memory_order_acquire); }
	void SetEnableMultiBoneComp(bool a_enabled) noexcept { g_enableMultiBoneComp.store(a_enabled, std::memory_order_release); }

	bool IsRespectDynamicHelmetHair() noexcept { return g_respectDynamicHelmetHair.load(std::memory_order_acquire); }
	void SetRespectDynamicHelmetHair(bool a_enabled) noexcept { g_respectDynamicHelmetHair.store(a_enabled, std::memory_order_release); }

	bool IsPauseUnderUnhandledHeadgear() noexcept { return g_pauseUnderUnhandledHeadgear.load(std::memory_order_acquire); }
	void SetPauseUnderUnhandledHeadgear(bool a_enabled) noexcept { g_pauseUnderUnhandledHeadgear.store(a_enabled, std::memory_order_release); }
}
