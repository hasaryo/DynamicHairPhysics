#include "HairDiscovery.h"
#include "MeshUpdater.h"
#include "REMathBridge.h"
#include "RestFrame.h"
#include "Settings.h"

#include "REX/W32/D3D11.h"

#include <algorithm>
#include <array>
#include <bit>
#include <cctype>
#include <cmath>
#include <cstring>
#include <format>
#include <string_view>
#include <unordered_set>

namespace DynamicHairPhysics::HairDiscovery
{
	namespace
	{
		const char* SafeStr(const char* a_str)
		{
			return (a_str && a_str[0] != '\0') ? a_str : "<unnamed>";
		}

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

		bool EndsWithCaseInsensitive(std::string_view a_haystack, std::string_view a_suffix)
		{
			if (a_suffix.size() > a_haystack.size()) {
				return false;
			}
			const auto tail = a_haystack.substr(a_haystack.size() - a_suffix.size());
			for (std::size_t i = 0; i < a_suffix.size(); ++i) {
				if (std::tolower(static_cast<unsigned char>(tail[i])) !=
				    std::tolower(static_cast<unsigned char>(a_suffix[i]))) {
					return false;
				}
			}
			return true;
		}

		bool StartsWithCaseInsensitive(std::string_view a_haystack, std::string_view a_prefix)
		{
			if (a_prefix.size() > a_haystack.size()) {
				return false;
			}
			for (std::size_t i = 0; i < a_prefix.size(); ++i) {
				if (std::tolower(static_cast<unsigned char>(a_haystack[i])) !=
				    std::tolower(static_cast<unsigned char>(a_prefix[i]))) {
					return false;
				}
			}
			return true;
		}

		bool IsCollisionProxyGeometry(RE::BSGeometry* a_geom)
		{
			if (!a_geom) {
				return true;
			}
			const char* name = a_geom->name.c_str();
			if (name && name[0] != '\0') {
				if (StartsWithCaseInsensitive(name, "Virtual")) {
					return true;
				}
			}
			if (a_geom->GetGeometryRuntimeData().shaderProperty.get() == nullptr) {
				return true;
			}
			return false;
		}

		bool HasHairDismemberSlot(RE::BSGeometry* a_geom)
		{
			if (!a_geom) {
				return false;
			}
			auto* skinInst = a_geom->GetGeometryRuntimeData().skinInstance.get();
			auto* dismember = netimmerse_cast<RE::BSDismemberSkinInstance*>(skinInst);
			if (!dismember) {
				return false;
			}
			const auto& rd = dismember->GetRuntimeData();
			if (!rd.partitions || rd.numPartitions <= 0 || rd.numPartitions >= 256) {
				return false;
			}
			for (std::int32_t i = 0; i < rd.numPartitions; ++i) {
				const std::uint16_t slot = rd.partitions[i].slot;
				if (slot == 31 || slot == 41 || slot == 131 || slot == 141) {
					return true;
				}
			}
			return false;
		}

		bool HasHdtExtraData(RE::BSGeometry* a_geom, RE::BSFaceGenNiNode* a_faceNode)
		{
			auto checkObj = [](const RE::NiObjectNET* a_obj) -> bool {
				if (!a_obj) {
					return false;
				}
				const std::uint16_t count = a_obj->GetExtraDataSize();
				for (std::uint16_t i = 0; i < count; ++i) {
					auto* ed = a_obj->GetExtraDataAt(i);
					if (!ed) {
						continue;
					}
					const char* edName = SafeStr(ed->GetName().c_str());
					if (ContainsCaseInsensitive(edName, "HDT")) {
						return true;
					}
					if (auto* strEd = netimmerse_cast<RE::NiStringExtraData*>(ed)) {
						if (strEd->value && ContainsCaseInsensitive(strEd->value, "HDT")) {
							return true;
						}
					}
				}
				return false;
			};

			if (checkObj(a_geom)) {
				return true;
			}
			int depth = 0;
			for (auto* p = a_geom ? a_geom->parent : nullptr; p && depth < 6; p = p->parent, ++depth) {
				if (p == a_faceNode || netimmerse_cast<RE::BSFaceGenNiNode*>(p)) {
					break;
				}
				if (checkObj(p)) {
					return true;
				}
			}
			return false;
		}

		bool IsStandardSkeletonBone(std::string_view a_name)
		{
			if (a_name.empty()) {
				return false;
			}
			if (ContainsCaseInsensitive(a_name, "hdt") || StartsWithCaseInsensitive(a_name, "SMPA")) {
				return false;
			}
			return ContainsCaseInsensitive(a_name, "Head") ||
			       ContainsCaseInsensitive(a_name, "Neck") ||
			       ContainsCaseInsensitive(a_name, "Spine") ||
			       ContainsCaseInsensitive(a_name, "Clavicle") ||
			       ContainsCaseInsensitive(a_name, "Root") ||
			       ContainsCaseInsensitive(a_name, "Pelvis") ||
			       ContainsCaseInsensitive(a_name, "COM") ||
			       ContainsCaseInsensitive(a_name, "Chest") ||
			       ContainsCaseInsensitive(a_name, "UpperArm") ||
			       ContainsCaseInsensitive(a_name, "Breast");
		}

		bool IsNonHairPartName(std::string_view a_name)
		{
			if (a_name.empty()) {
				return false;
			}
			constexpr std::array<std::string_view, 13> kNonHairTokens{
				"horns", "scalp", "shaved", "beard", "mustache", "moustache", "sideburn", "stubble", "tusk", "collision", "hairpin", "barrette", "tiara"
			};
			for (const auto tok : kNonHairTokens) {
				if (ContainsCaseInsensitive(a_name, tok)) {
					return true;
				}
			}
			if (ContainsCaseInsensitive(a_name, "brow") && !ContainsCaseInsensitive(a_name, "brown")) {
				return true;
			}
			return false;
		}

		bool IsLikelyHairlineName(std::string_view a_name)
		{
			if (a_name.empty()) {
				return false;
			}
			return ContainsCaseInsensitive(a_name, "hairline") || EndsWithCaseInsensitive(a_name, "hl");
		}

		HeadEllipsoid BuildHeadEllipsoid(RE::Actor* a_actor, RE::BSFaceGenNiNode* a_faceNode)
		{
			HeadEllipsoid          result;
			RE::BSDynamicTriShape* headShape = nullptr;

			if (a_actor && a_faceNode) {
				if (auto* npc = a_actor->GetActorBase()) {
					auto* facePart = npc->GetCurrentHeadPartByType(RE::BGSHeadPart::HeadPartType::kFace);
					if (!facePart) {
						facePart = npc->GetHeadPartByType(RE::BGSHeadPart::HeadPartType::kFace);
					}
					if (facePart) {
						if (auto* obj = a_faceNode->GetObjectByName(facePart->formEditorID)) {
							headShape = obj->AsDynamicTriShape();
						}
					}
				}
				if (!headShape) {
					for (const auto& child : a_faceNode->GetChildren()) {
						if (!child) {
							continue;
						}
						if (auto* dyn = child->AsDynamicTriShape()) {
							if (ContainsCaseInsensitive(SafeStr(dyn->name.c_str()), "Head")) {
								headShape = dyn;
								break;
							}
						}
					}
				}
			}

			if (!headShape) {
				return result;
			}

			const auto* skinInst = headShape->GetGeometryRuntimeData().skinInstance.get();
			const auto* skinData = skinInst ? skinInst->skinData.get() : nullptr;
			if (!skinInst || !skinData || !skinInst->bones) {
				return result;
			}

			RE::NiTransform   skinToHead{};
			bool              foundHead = false;
			const std::uint32_t boneCount = (std::min)(skinData->GetBoneCount(), 1024u);
			for (std::uint32_t i = 0; i < boneCount; ++i) {
				const auto* bone = skinInst->bones[i];
				if (bone && bone->name == "NPC Head [Head]") {
					skinToHead = skinData->GetBoneDataSkinToBone(i);
					foundHead = true;
					break;
				}
			}
			if (!foundHead) {
				return result;
			}

			const auto    vertCount = headShape->GetTrishapeRuntimeData().vertexCount;
			auto&         dynData = headShape->GetDynamicTrishapeRuntimeData();
			Math::AABB    craniumAABB;
			std::uint32_t craniumVerts = 0;

			{
				RE::BSSpinLockGuard locker(dynData.lock);
				if (dynData.dynamicData && vertCount > 0 &&
				    dynData.dataSize >= static_cast<std::uint32_t>(vertCount) * 16u) {
					const auto* floats = static_cast<const float*>(dynData.dynamicData);
					for (std::uint16_t i = 0; i < vertCount; ++i) {
						const float x = floats[i * 4 + 0];
						const float y = floats[i * 4 + 1];
						const float z = floats[i * 4 + 2];
						if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
							continue;
						}
						const Math::Vec3 pHead = Math::FromNi(skinToHead * RE::NiPoint3(x, y, z));
						result.headAABB.Expand(pHead);
						if (pHead.z > -1.0f) {
							craniumAABB.Expand(pHead);
							++craniumVerts;
						}
					}
				}
			}

			if (craniumVerts >= 50 && craniumAABB.IsValid()) {
				const Math::Vec3 c = craniumAABB.Centroid();
				const Math::Vec3 r = craniumAABB.Size() * 0.5f;
				result.center = { c.x, c.y - r.y * 0.08f, c.z };
				result.radii = { r.x, r.y * 0.92f, r.z };
			}
			result.sourceName = SafeStr(headShape->name.c_str());
			result.valid = result.headAABB.IsValid();
			return result;
		}

		constexpr std::array<RE::BIPED_OBJECT, 14> kBodyArmorBipedSlots{
			RE::BIPED_OBJECTS::kBody,
			RE::BIPED_OBJECTS::kForearms,
			RE::BIPED_OBJECTS::kAmulet,
			RE::BIPED_OBJECTS::kModNeck,
			RE::BIPED_OBJECTS::kModChestPrimary,
			RE::BIPED_OBJECTS::kModBack,
			RE::BIPED_OBJECTS::kModMisc1,
			RE::BIPED_OBJECTS::kModPelvisPrimary,
			RE::BIPED_OBJECTS::kModPelvisSecondary,
			RE::BIPED_OBJECTS::kModChestSecondary,
			RE::BIPED_OBJECTS::kModShoulder,
			RE::BIPED_OBJECTS::kModArmLeft,
			RE::BIPED_OBJECTS::kModArmRight,
			RE::BIPED_OBJECTS::kModMisc2
		};

		float HalfToFloat(std::uint16_t a_h) noexcept
		{
			const std::uint32_t sign = static_cast<std::uint32_t>(a_h & 0x8000u) << 16;
			const std::uint32_t exp = (a_h >> 10) & 0x1Fu;
			const std::uint32_t mant = a_h & 0x03FFu;

			std::uint32_t outBits = 0;
			if (exp == 0) {
				if (mant == 0) {
					outBits = sign;
				} else {
					std::uint32_t m = mant;
					std::uint32_t e = 127 - 14;
					while ((m & 0x0400u) == 0) {
						m <<= 1;
						--e;
					}
					m &= 0x03FFu;
					outBits = sign | (e << 23) | (m << 13);
				}
			} else if (exp == 31) {
				outBits = sign | 0x7F800000u | (mant << 13);
			} else {
				outBits = sign | ((exp + (127 - 15)) << 23) | (mant << 13);
			}
			return std::bit_cast<float>(outBits);
		}

		std::uint32_t ComputePositionByteWidth(RE::BSGraphics::VertexDesc& a_vdesc, std::uint32_t a_stride)
		{
			using Attr = RE::BSGraphics::Vertex::Attribute;
			const std::uint32_t posOff = a_vdesc.GetAttributeOffset(Attr::VA_POSITION);
			std::uint32_t       nextOff = a_stride;

			constexpr std::array<Attr, 7> kOtherAttrs{
				Attr::VA_TEXCOORD0,
				Attr::VA_TEXCOORD1,
				Attr::VA_NORMAL,
				Attr::VA_BINORMAL,
				Attr::VA_COLOR,
				Attr::VA_SKINNING,
				Attr::VA_EYEDATA
			};

			for (const auto attr : kOtherAttrs) {
				const std::uint32_t off = a_vdesc.GetAttributeOffset(attr);
				if (off > posOff && off < nextOff) {
					nextOff = off;
				}
			}
			return (nextOff > posOff) ? (nextOff - posOff) : 0u;
		}

		enum class BodyBoneGroup : std::uint8_t
		{
			kUnknown = 0,
			kDrop,
			kTorso,
			kLBreast,
			kRBreast,
			kLClavicle,
			kRClavicle,
			kLUpperArm,
			kRUpperArm,
			kLForearm,
			kRForearm
		};

		[[nodiscard]] bool IsLeftBoneToken(std::string_view a_name) noexcept
		{
			return ContainsCaseInsensitive(a_name, " L ") ||
			       StartsWithCaseInsensitive(a_name, "L ") ||
			       StartsWithCaseInsensitive(a_name, "L_") ||
			       ContainsCaseInsensitive(a_name, "_L_") ||
			       ContainsCaseInsensitive(a_name, "Left") ||
			       ContainsCaseInsensitive(a_name, "[L");
		}

		[[nodiscard]] bool IsRightBoneToken(std::string_view a_name) noexcept
		{
			return ContainsCaseInsensitive(a_name, " R ") ||
			       StartsWithCaseInsensitive(a_name, "R ") ||
			       StartsWithCaseInsensitive(a_name, "R_") ||
			       ContainsCaseInsensitive(a_name, "_R_") ||
			       ContainsCaseInsensitive(a_name, "Right") ||
			       ContainsCaseInsensitive(a_name, "[R");
		}

		[[nodiscard]] std::int32_t MatchCollisionBoneId(std::string_view a_name) noexcept
		{
			if (a_name.empty()) {
				return -1;
			}
			if (StartsWithCaseInsensitive(a_name, "NPC Head")) return static_cast<std::int32_t>(CollisionBoneId::kHead);
			if (StartsWithCaseInsensitive(a_name, "NPC Neck")) return static_cast<std::int32_t>(CollisionBoneId::kNeck);
			if (StartsWithCaseInsensitive(a_name, "NPC Spine2")) return static_cast<std::int32_t>(CollisionBoneId::kSpine2);
			if (StartsWithCaseInsensitive(a_name, "NPC Spine1")) return static_cast<std::int32_t>(CollisionBoneId::kSpine1);
			if (StartsWithCaseInsensitive(a_name, "NPC Spine ") || a_name == "NPC Spine" || StartsWithCaseInsensitive(a_name, "NPC Spine[")) {
				return static_cast<std::int32_t>(CollisionBoneId::kSpine0);
			}
			if (StartsWithCaseInsensitive(a_name, "NPC Pelvis")) return static_cast<std::int32_t>(CollisionBoneId::kPelvis);
			if (StartsWithCaseInsensitive(a_name, "NPC L Clavicle")) return static_cast<std::int32_t>(CollisionBoneId::kLClavicle);
			if (StartsWithCaseInsensitive(a_name, "NPC R Clavicle")) return static_cast<std::int32_t>(CollisionBoneId::kRClavicle);
			if (StartsWithCaseInsensitive(a_name, "NPC L UpperArm")) return static_cast<std::int32_t>(CollisionBoneId::kLUpperArm);
			if (StartsWithCaseInsensitive(a_name, "NPC R UpperArm")) return static_cast<std::int32_t>(CollisionBoneId::kRUpperArm);
			if (StartsWithCaseInsensitive(a_name, "NPC L Forearm")) return static_cast<std::int32_t>(CollisionBoneId::kLForearm);
			if (StartsWithCaseInsensitive(a_name, "NPC R Forearm")) return static_cast<std::int32_t>(CollisionBoneId::kRForearm);
			if (StartsWithCaseInsensitive(a_name, "NPC L Breast") || StartsWithCaseInsensitive(a_name, "L Breast")) {
				return static_cast<std::int32_t>(CollisionBoneId::kLBreast);
			}
			if (StartsWithCaseInsensitive(a_name, "NPC R Breast") || StartsWithCaseInsensitive(a_name, "R Breast")) {
				return static_cast<std::int32_t>(CollisionBoneId::kRBreast);
			}
			return -1;
		}

		[[nodiscard]] BodyBoneGroup ClassifyBodyBoneGroup(std::string_view a_name) noexcept
		{
			if (a_name.empty()) {
				return BodyBoneGroup::kUnknown;
			}
			constexpr std::array<std::string_view, 18> kDropTokens{
				"Hand", "Finger", "Thumb", "Thigh", "Calf", "Foot", "Toe",
				"Weapon", "Shield", "Quiver", "Tail", "Wing", "Head", "Face",
				"Genital", "Anus", "Vagina", "Schlong"
			};
			for (const auto tok : kDropTokens) {
				if (ContainsCaseInsensitive(a_name, tok)) {
					return BodyBoneGroup::kDrop;
				}
			}
			if (ContainsCaseInsensitive(a_name, "Breast") || ContainsCaseInsensitive(a_name, "Boob")) {
				if (IsLeftBoneToken(a_name)) return BodyBoneGroup::kLBreast;
				if (IsRightBoneToken(a_name)) return BodyBoneGroup::kRBreast;
				return BodyBoneGroup::kTorso;
			}
			if (ContainsCaseInsensitive(a_name, "Forearm") || ContainsCaseInsensitive(a_name, "Elbow") || ContainsCaseInsensitive(a_name, "Wrist")) {
				if (IsLeftBoneToken(a_name)) return BodyBoneGroup::kLForearm;
				if (IsRightBoneToken(a_name)) return BodyBoneGroup::kRForearm;
			}
			if (ContainsCaseInsensitive(a_name, "UpperArm") || ContainsCaseInsensitive(a_name, "Upperarm") || ContainsCaseInsensitive(a_name, "Bicep")) {
				if (IsLeftBoneToken(a_name)) return BodyBoneGroup::kLUpperArm;
				if (IsRightBoneToken(a_name)) return BodyBoneGroup::kRUpperArm;
			}
			if (ContainsCaseInsensitive(a_name, "Clavicle") || ContainsCaseInsensitive(a_name, "Pauldron") || ContainsCaseInsensitive(a_name, "Shoulder")) {
				if (IsLeftBoneToken(a_name)) return BodyBoneGroup::kLClavicle;
				if (IsRightBoneToken(a_name)) return BodyBoneGroup::kRClavicle;
				return BodyBoneGroup::kTorso;
			}
			constexpr std::array<std::string_view, 14> kTorsoTokens{
				"Spine", "Neck", "Chest", "Pelvis", "COM", "Root", "Belly",
				"Butt", "Back", "Torso", "Collar", "Cloak", "Cape", "Mantle"
			};
			for (const auto tok : kTorsoTokens) {
				if (ContainsCaseInsensitive(a_name, tok)) {
					return BodyBoneGroup::kTorso;
				}
			}
			return BodyBoneGroup::kUnknown;
		}

		struct RobustMaxTracker
		{
			std::array<float, 4> top{};
			std::uint32_t        count{ 0 };

			void Add(float a_val) noexcept
			{
				if (!std::isfinite(a_val) || a_val <= 0.0f) {
					return;
				}
				++count;
				if (a_val > top[0]) {
					top[3] = top[2];
					top[2] = top[1];
					top[1] = top[0];
					top[0] = a_val;
				} else if (a_val > top[1]) {
					top[3] = top[2];
					top[2] = top[1];
					top[1] = a_val;
				} else if (a_val > top[2]) {
					top[3] = top[2];
					top[2] = a_val;
				} else if (a_val > top[3]) {
					top[3] = a_val;
				}
			}

			[[nodiscard]] float EstimateOuter() const noexcept
			{
				if (count == 0) {
					return 0.0f;
				}
				if (count >= 36 && top[2] > 0.0f) {
					return top[2];
				}
				if (count >= 12 && top[1] > 0.0f) {
					return top[1];
				}
				return top[0];
			}
		};

		[[nodiscard]] float PointToSegmentDistAndT(
			const Math::Vec3& a_p,
			const Math::Vec3& a_a,
			const Math::Vec3& a_b,
			float&            a_outT) noexcept
		{
			const Math::Vec3 ab = a_b - a_a;
			const float      abSq = ab.LengthSq();
			if (abSq < 1e-6f) {
				a_outT = 0.0f;
				return (a_p - a_a).Length();
			}
			const float tRaw = (a_p - a_a).Dot(ab) / abSq;
			a_outT = tRaw;
			const float      tClamped = std::clamp(tRaw, 0.0f, 1.0f);
			const Math::Vec3 closest = a_a + ab * tClamped;
			return (a_p - closest).Length();
		}

		BodySurfaceProfile BuildBodySurfaceProfile(
			RE::Actor*                                  a_actor,
			const SkeletonBoneCache&                    a_bones,
			const HeadgearInterop::ActorHeadgearStatus& a_headgearStatus,
			RE::NiAVObject*                             a_faceNode)
		{
			BodySurfaceProfile profile;
			if (!a_actor) {
				return profile;
			}

			profile.armorFingerprint = ComputeBodyArmorFingerprint(a_actor);
			profile.hasEquippedBodyArmor =
				(a_actor->GetWornArmor(RE::BGSBipedObjectForm::BipedObjectSlot::kBody) != nullptr);

			const auto& biped = a_actor->GetBiped(false);
			if (!biped) {
				return profile;
			}

			std::unordered_set<const RE::TESForm*> wornWigSet(
				a_headgearStatus.wornWigArmors.begin(),
				a_headgearStatus.wornWigArmors.end());

			std::unordered_set<const RE::NiAVObject*> seenClones;
			std::unordered_set<const RE::BSGeometry*> seenGeoms;
			std::vector<RE::BSGeometry*>              bodyGeoms;

			for (const auto slot : kBodyArmorBipedSlots) {
				const auto& bipObj = biped->objects[slot];
				if (!bipObj.partClone) {
					continue;
				}
				if (bipObj.item && wornWigSet.contains(bipObj.item)) {
					continue;
				}
				auto* clone = bipObj.partClone.get();
				if (clone->GetAppCulled() || !seenClones.insert(clone).second) {
					continue;
				}
				RE::BSVisit::TraverseScenegraphGeometries(clone, [&](RE::BSGeometry* a_geom) {
					if (!a_geom || a_geom->GetAppCulled() || !seenGeoms.insert(a_geom).second) {
						return RE::BSVisit::BSVisitControl::kContinue;
					}
					if (IsCollisionProxyGeometry(a_geom) || HasHairDismemberSlot(a_geom)) {
						return RE::BSVisit::BSVisitControl::kContinue;
					}
					bodyGeoms.push_back(a_geom);
					return RE::BSVisit::BSVisitControl::kContinue;
				});
			}

			if (bodyGeoms.empty()) {
				return profile;
			}

			constexpr std::size_t kBC = SkeletonBoneCache::kBoneCount;
			constexpr auto        kNeck = static_cast<std::size_t>(CollisionBoneId::kNeck);
			constexpr auto        kSpine2 = static_cast<std::size_t>(CollisionBoneId::kSpine2);
			constexpr auto        kSpine1 = static_cast<std::size_t>(CollisionBoneId::kSpine1);
			constexpr auto        kSpine0 = static_cast<std::size_t>(CollisionBoneId::kSpine0);
			constexpr auto        kPelvis = static_cast<std::size_t>(CollisionBoneId::kPelvis);
			constexpr auto        kLClavicle = static_cast<std::size_t>(CollisionBoneId::kLClavicle);
			constexpr auto        kRClavicle = static_cast<std::size_t>(CollisionBoneId::kRClavicle);
			constexpr auto        kLUpperArm = static_cast<std::size_t>(CollisionBoneId::kLUpperArm);
			constexpr auto        kRUpperArm = static_cast<std::size_t>(CollisionBoneId::kRUpperArm);
			constexpr auto        kLForearm = static_cast<std::size_t>(CollisionBoneId::kLForearm);
			constexpr auto        kRForearm = static_cast<std::size_t>(CollisionBoneId::kRForearm);
			constexpr auto        kLBreast = static_cast<std::size_t>(CollisionBoneId::kLBreast);
			constexpr auto        kRBreast = static_cast<std::size_t>(CollisionBoneId::kRBreast);

			struct ShapeBoneMap
			{
				RE::BSGeometry*                       geom{ nullptr };
				std::array<Math::Transform, kBC>      skinToBone{};
				std::array<bool, kBC>                 hasBone{};
				Math::Transform                       lHandSkinToBone{};
				Math::Transform                       rHandSkinToBone{};
				bool                                  hasLHand{ false };
				bool                                  hasRHand{ false };
				std::vector<BodyBoneGroup>            boneGroups;
				int                                   refScore{ 0 };
			};

			std::vector<ShapeBoneMap> shapeMaps;
			shapeMaps.reserve(bodyGeoms.size());
			std::size_t bestRefIdx = static_cast<std::size_t>(-1);
			int         bestRefScore = -1;

			for (auto* geom : bodyGeoms) {
				const auto* skinInst = geom->GetGeometryRuntimeData().skinInstance.get();
				const auto* skinData = skinInst ? skinInst->skinData.get() : nullptr;
				if (!skinInst || !skinData || !skinInst->bones) {
					continue;
				}
				const std::uint32_t boneCount = (std::min)(skinData->GetBoneCount(), 1024u);
				if (boneCount == 0) {
					continue;
				}

				ShapeBoneMap sm;
				sm.geom = geom;
				sm.boneGroups.assign(boneCount, BodyBoneGroup::kUnknown);

				for (std::uint32_t b = 0; b < boneCount; ++b) {
					const auto* bone = skinInst->bones[b];
					if (!bone || bone->name.empty()) {
						continue;
					}
					const std::string_view bName = bone->name.c_str();
					sm.boneGroups[b] = ClassifyBodyBoneGroup(bName);
					const std::int32_t cid = MatchCollisionBoneId(bName);
					if (cid >= 0 && static_cast<std::size_t>(cid) < kBC && !sm.hasBone[static_cast<std::size_t>(cid)]) {
						sm.skinToBone[static_cast<std::size_t>(cid)] = Math::FromNi(skinData->GetBoneDataSkinToBone(b));
						sm.hasBone[static_cast<std::size_t>(cid)] = true;
					} else if (!sm.hasLHand && (StartsWithCaseInsensitive(bName, "NPC L Hand") || StartsWithCaseInsensitive(bName, "L Hand"))) {
						sm.lHandSkinToBone = Math::FromNi(skinData->GetBoneDataSkinToBone(b));
						sm.hasLHand = true;
					} else if (!sm.hasRHand && (StartsWithCaseInsensitive(bName, "NPC R Hand") || StartsWithCaseInsensitive(bName, "R Hand"))) {
						sm.rHandSkinToBone = Math::FromNi(skinData->GetBoneDataSkinToBone(b));
						sm.hasRHand = true;
					}
				}

				int score = 0;
				if (sm.hasBone[kSpine2]) score += 10;
				if (sm.hasBone[kNeck]) score += 10;
				if (sm.hasBone[kLUpperArm] && sm.hasBone[kRUpperArm]) score += 8;
				if (sm.hasBone[kLClavicle] && sm.hasBone[kRClavicle]) score += 6;
				if (sm.hasBone[kSpine1]) score += 3;
				if (sm.hasBone[kSpine0]) score += 2;
				if (sm.hasBone[kPelvis]) score += 2;
				if (sm.hasBone[kLForearm] && sm.hasBone[kRForearm]) score += 2;
				sm.refScore = score;

				if (score > bestRefScore) {
					bestRefScore = score;
					bestRefIdx = shapeMaps.size();
				}
				shapeMaps.push_back(std::move(sm));
			}

			if (shapeMaps.empty() || bestRefIdx >= shapeMaps.size() || bestRefScore < 10) {
				return profile;
			}

			// Build canonical animation-invariant Bind Torso Space from the primary reference shape's inverse bind poses
			const auto&                  refSM = shapeMaps[bestRefIdx];
			std::array<Math::Vec3, kBC>  bindSkinPos{};
			std::array<bool, kBC>        bindValid{};
			for (std::size_t i = 0; i < kBC; ++i) {
				if (refSM.hasBone[i]) {
					bindSkinPos[i] = refSM.skinToBone[i].Inverse().pos;
					bindValid[i] = bindSkinPos[i].IsFinite();
				}
			}

			// Body meshes (CBBE/3BA/vanilla) and open-collar armors rarely skin to NPC Neck [Neck]. Reconstruct
			// its exact bind position in refSM's skin space from the live Spine2->Neck offset (or a secondary
			// shape that carries both) so Bind Torso Space matches the live Neck->Spine2 frame instead of tilting
			// backward along Spine2->Spine1 (~14 deg / ~4-5u inward error across the upper back and shoulder blades).
			if (!bindValid[kNeck] && refSM.hasBone[kSpine2] && bindValid[kSpine2]) {
				const auto* liveSp2 = a_bones.bones[kSpine2].get();
				const auto* liveNk = a_bones.bones[kNeck].get();
				if (liveSp2 && liveNk) {
					const Math::Vec3 liveNeckInSp2 = Math::FromNi(liveSp2->world.Invert() * liveNk->world.translate);
					Math::Vec3       predNeck{};
					if (RestFrame::ReconstructBindNeckFromSpine2(
							refSM.skinToBone[kSpine2],
							liveNeckInSp2,
							bindSkinPos[kSpine1],
							bindValid[kSpine1],
							predNeck)) {
						bindSkinPos[kNeck] = predNeck;
						bindValid[kNeck] = true;
					}
				}
				if (!bindValid[kNeck]) {
					for (const auto& sm : shapeMaps) {
						if (sm.hasBone[kNeck] && sm.hasBone[kSpine2]) {
							const Math::Transform smToRef = refSM.skinToBone[kSpine2].Inverse().Compose(sm.skinToBone[kSpine2]);
							const Math::Vec3      cand = smToRef.ApplyPoint(sm.skinToBone[kNeck].Inverse().pos);
							if (cand.IsFinite()) {
								const float len = (cand - bindSkinPos[kSpine2]).Length();
								if (len >= 10.0f && len <= 38.0f &&
								    (!bindValid[kSpine1] || (cand - bindSkinPos[kSpine2]).Dot(bindSkinPos[kSpine2] - bindSkinPos[kSpine1]) > 0.0f)) {
									bindSkinPos[kNeck] = cand;
									bindValid[kNeck] = true;
									break;
								}
							}
						}
					}
				}
			}

			Math::Vec3 bindUp{ 0.0f, 0.0f, 1.0f };
			if (bindValid[kNeck] && bindValid[kSpine2]) {
				const Math::Vec3 u = (bindSkinPos[kNeck] - bindSkinPos[kSpine2]).Normalized();
				if (u.LengthSq() > 1e-6f) {
					bindUp = u;
				}
			} else if (bindValid[kSpine2] && bindValid[kSpine1]) {
				const Math::Vec3 u = (bindSkinPos[kSpine2] - bindSkinPos[kSpine1]).Normalized();
				if (u.LengthSq() > 1e-6f) {
					bindUp = u;
				}
			}

			Math::Vec3 bindRight{ 1.0f, 0.0f, 0.0f };
			if (bindValid[kLUpperArm] && bindValid[kRUpperArm]) {
				const Math::Vec3 r = (bindSkinPos[kRUpperArm] - bindSkinPos[kLUpperArm]).Normalized();
				if (r.LengthSq() > 1e-6f) {
					bindRight = r;
				}
			} else if (bindValid[kLClavicle] && bindValid[kRClavicle]) {
				const Math::Vec3 r = (bindSkinPos[kRClavicle] - bindSkinPos[kLClavicle]).Normalized();
				if (r.LengthSq() > 1e-6f) {
					bindRight = r;
				}
			}
			bindRight = (bindRight - bindUp * bindRight.Dot(bindUp)).Normalized();
			if (bindRight.LengthSq() < 1e-6f) {
				const Math::Vec3 fb = (std::abs(bindUp.x) < 0.8f) ? Math::Vec3{ 1.0f, 0.0f, 0.0f } : Math::Vec3{ 0.0f, 1.0f, 0.0f };
				bindRight = (fb - bindUp * fb.Dot(bindUp)).Normalized();
			}

			Math::Vec3 bindFwd = bindUp.Cross(bindRight).Normalized();
			if (bindValid[kNeck] && (bindValid[kLClavicle] || bindValid[kRClavicle])) {
				const Math::Vec3 midClav = (bindValid[kLClavicle] && bindValid[kRClavicle])
				                               ? ((bindSkinPos[kLClavicle] + bindSkinPos[kRClavicle]) * 0.5f)
				                               : (bindValid[kLClavicle] ? bindSkinPos[kLClavicle] : bindSkinPos[kRClavicle]);
				if (bindFwd.Dot(midClav - bindSkinPos[kNeck]) < -0.5f) {
					bindFwd = -bindFwd;
					bindRight = bindFwd.Cross(bindUp).Normalized();
				}
			}

			const Math::Vec3 bindOrigin = bindValid[kNeck]
			                                  ? bindSkinPos[kNeck]
			                                  : (bindValid[kSpine2] ? (bindSkinPos[kSpine2] + bindUp * 22.0f) : Math::Vec3{});

			Math::Transform refSkinToBindTorso;
			refSkinToBindTorso.rot = Math::Mat3::FromColumns(bindRight, bindFwd, bindUp).Transpose();
			refSkinToBindTorso.pos = refSkinToBindTorso.rot.MulVec(-bindOrigin);
			refSkinToBindTorso.scale = 1.0f;

			std::array<Math::Transform, kBC> boneToBindTorso{};
			std::array<Math::Vec3, kBC>      bindBonePos{};
			std::array<bool, kBC>            hasBoneToBind{};
			Math::Vec3                       bindLHandPos{};
			Math::Vec3                       bindRHandPos{};
			bool                             hasBindLHand = false;
			bool                             hasBindRHand = false;
			for (std::size_t i = 0; i < kBC; ++i) {
				if (refSM.hasBone[i] && bindValid[i]) {
					boneToBindTorso[i] = refSkinToBindTorso.Compose(refSM.skinToBone[i].Inverse());
					bindBonePos[i] = refSkinToBindTorso.ApplyPoint(bindSkinPos[i]);
					hasBoneToBind[i] = true;
				}
			}
			// Keep the reconstructed Neck position available for spine knots, liveScale, and head-frame anchoring
			// without exposing a fake boneToBindTorso rotation for secondary shape alignment.
			if (!hasBoneToBind[kNeck] && bindValid[kNeck]) {
				bindBonePos[kNeck] = refSkinToBindTorso.ApplyPoint(bindSkinPos[kNeck]);
			}
			if (refSM.hasLHand) {
				const Math::Vec3 p = refSkinToBindTorso.ApplyPoint(refSM.lHandSkinToBone.Inverse().pos);
				if (p.IsFinite()) {
					bindLHandPos = p;
					hasBindLHand = true;
				}
			}
			if (refSM.hasRHand) {
				const Math::Vec3 p = refSkinToBindTorso.ApplyPoint(refSM.rHandSkinToBone.Inverse().pos);
				if (p.IsFinite()) {
					bindRHandPos = p;
					hasBindRHand = true;
				}
			}

			// Propagate any extra bones present on secondary shapes (e.g. L/R Breast, Forearms, Hands) into bind torso space
			constexpr std::array<std::size_t, 11> kAnchorPriority{
				kSpine2, kNeck, kSpine1, kLClavicle, kRClavicle, kLUpperArm, kRUpperArm, kSpine0, kPelvis, kLForearm, kRForearm
			};
			for (const auto& sm : shapeMaps) {
				Math::Transform shapeToBind{};
				bool            aligned = false;
				for (const auto aid : kAnchorPriority) {
					if (sm.hasBone[aid] && hasBoneToBind[aid]) {
						shapeToBind = boneToBindTorso[aid].Compose(sm.skinToBone[aid]);
						aligned = true;
						break;
					}
				}
				if (!aligned) {
					continue;
				}
				for (std::size_t i = 0; i < kBC; ++i) {
					if (sm.hasBone[i] && !hasBoneToBind[i]) {
						const Math::Vec3 p = shapeToBind.ApplyPoint(sm.skinToBone[i].Inverse().pos);
						if (p.IsFinite()) {
							boneToBindTorso[i] = shapeToBind.Compose(sm.skinToBone[i].Inverse());
							bindBonePos[i] = p;
							hasBoneToBind[i] = true;
						}
					}
				}
				if (sm.hasLHand && !hasBindLHand) {
					const Math::Vec3 p = shapeToBind.ApplyPoint(sm.lHandSkinToBone.Inverse().pos);
					if (p.IsFinite()) {
						bindLHandPos = p;
						hasBindLHand = true;
					}
				}
				if (sm.hasRHand && !hasBindRHand) {
					const Math::Vec3 p = shapeToBind.ApplyPoint(sm.rHandSkinToBone.Inverse().pos);
					if (p.IsFinite()) {
						bindRHandPos = p;
						hasBindRHand = true;
					}
				}
			}

			const bool hasNeckBindPos = hasBoneToBind[kNeck] || bindValid[kNeck];
			if (hasNeckBindPos && hasBoneToBind[kSpine2]) {
				profile.bindNeckToSpine2Len = std::clamp((bindBonePos[kNeck] - bindBonePos[kSpine2]).Length(), 14.0f, 34.0f);
			}

			// Bind-pose Head bone in Bind Torso Space. Body meshes rarely carry the Head bone, so it is chained through a
			// head-part mesh (face, hair) that is skinned to both Head and a torso bone. Without it the rest pose would
			// have to assume the torso stands straight under the head, which it never does in Skyrim's bind pose.
			{
				constexpr auto kHead = static_cast<std::size_t>(CollisionBoneId::kHead);
				const Math::Vec3 neckInTorso = hasNeckBindPos ? bindBonePos[kNeck] : Math::Vec3{};

				// Only when the reference mesh itself carries the Head bone: a Head propagated from a secondary shape was
				// chained through an anchor bone's rotation, which drifts between meshes.
				if (refSM.hasBone[kHead] && hasBoneToBind[kHead] &&
				    RestFrame::IsPlausibleBindHead(boneToBindTorso[kHead], neckInTorso)) {
					profile.hasBindHead = true;
					profile.bindHeadToTorso = boneToBindTorso[kHead];
					profile.bindNeckInTorso = neckInTorso;
					profile.bindHeadSource = "body";
				}

				if (!profile.hasBindHead && a_faceNode) {
					// Closest anchor first: the Neck is the Head's parent, so it carries the least authoring drift.
					constexpr std::array<std::size_t, 6> kHeadAnchors{
						kNeck, kSpine2, kSpine1, kLClavicle, kRClavicle, kSpine0
					};
					int bestScore = -1;
					RE::BSVisit::TraverseScenegraphGeometries(a_faceNode, [&](RE::BSGeometry* a_geom) {
						const auto* skinInst = a_geom ? a_geom->GetGeometryRuntimeData().skinInstance.get() : nullptr;
						const auto* skinData = skinInst ? skinInst->skinData.get() : nullptr;
						if (!skinInst || !skinData || !skinInst->bones) {
							return RE::BSVisit::BSVisitControl::kContinue;
						}
						std::array<Math::Transform, kBC> skinToBone{};
						std::array<bool, kBC>            hasBone{};
						const std::uint32_t              boneCount = (std::min)(skinData->GetBoneCount(), 1024u);
						for (std::uint32_t b = 0; b < boneCount; ++b) {
							const auto* bone = skinInst->bones[b];
							if (!bone || bone->name.empty()) {
								continue;
							}
							const std::int32_t cid = MatchCollisionBoneId(bone->name.c_str());
							if (cid >= 0 && static_cast<std::size_t>(cid) < kBC && !hasBone[static_cast<std::size_t>(cid)]) {
								skinToBone[static_cast<std::size_t>(cid)] = Math::FromNi(skinData->GetBoneDataSkinToBone(b));
								hasBone[static_cast<std::size_t>(cid)] = true;
							}
						}
						if (!hasBone[kHead]) {
							return RE::BSVisit::BSVisitControl::kContinue;
						}
						const std::string_view geomName = SafeStr(a_geom->name.c_str());
						for (std::size_t ai = 0; ai < kHeadAnchors.size(); ++ai) {
							const std::size_t aid = kHeadAnchors[ai];
							const bool        hasAnchorPos = hasBoneToBind[aid] || (aid == kNeck && hasNeckBindPos);
							if (!hasBone[aid] || !hasAnchorPos) {
								continue;
							}
							const int score = static_cast<int>(kHeadAnchors.size() - ai) * 10 +
							                  (ContainsCaseInsensitive(geomName, "Head") ? 1 : 0);
							if (score > bestScore) {
								const Math::Transform headToTorso = RestFrame::HeadToTorsoFromPositions(
									refSkinToBindTorso.rot, bindBonePos[aid], skinToBone[kHead], skinToBone[aid]);
								if (RestFrame::IsPlausibleBindHead(headToTorso, neckInTorso)) {
									bestScore = score;
									profile.hasBindHead = true;
									profile.bindHeadToTorso = headToTorso;
									profile.bindNeckInTorso = neckInTorso;
									profile.bindHeadSource = std::format(
										"{} via {}",
										geomName.empty() ? std::string_view{ "<unnamed>" } : geomName,
										CollisionBoneLabel(static_cast<CollisionBoneId>(aid)));
								}
							}
							break;
						}
						return RE::BSVisit::BSVisitControl::kContinue;
					});
				}
			}

			float shoulderHalfSpan = 13.5f;
			if (hasBoneToBind[kLUpperArm] && hasBoneToBind[kRUpperArm]) {
				shoulderHalfSpan = std::clamp((bindBonePos[kRUpperArm] - bindBonePos[kLUpperArm]).Length() * 0.5f, 9.0f, 20.0f);
			}

			// Bind-pose spine centerline polyline (Neck -> Spine2 -> Spine1 -> Spine0 -> Pelvis) in Bind Torso Space
			struct SpineKnot
			{
				float z;
				float x;
				float y;
			};
			std::vector<SpineKnot> bindSpineKnots;
			bindSpineKnots.reserve(5);
			auto addKnot = [&](std::size_t a_id) {
				if (hasBoneToBind[a_id] || (a_id == kNeck && hasNeckBindPos)) {
					bindSpineKnots.push_back({ bindBonePos[a_id].z, bindBonePos[a_id].x, bindBonePos[a_id].y });
				}
			};
			addKnot(kNeck);
			addKnot(kSpine2);
			addKnot(kSpine1);
			addKnot(kSpine0);
			addKnot(kPelvis);
			std::sort(bindSpineKnots.begin(), bindSpineKnots.end(), [](const SpineKnot& a_a, const SpineKnot& a_b) {
				return a_a.z > a_b.z;  // descending Z (Neck down to Pelvis)
			});

			auto evalBindSpineCenter = [&](float a_zt, float& a_outCX, float& a_outCY) noexcept {
				if (bindSpineKnots.empty()) {
					a_outCX = 0.0f;
					a_outCY = 0.0f;
					return;
				}
				if (a_zt >= bindSpineKnots.front().z) {
					a_outCX = bindSpineKnots.front().x;
					a_outCY = bindSpineKnots.front().y;
					return;
				}
				for (std::size_t i = 0; i + 1 < bindSpineKnots.size(); ++i) {
					const auto& k0 = bindSpineKnots[i];
					const auto& k1 = bindSpineKnots[i + 1];
					if (a_zt >= k1.z) {
						const float span = k0.z - k1.z;
						const float t = (span > 1e-4f) ? std::clamp((k0.z - a_zt) / span, 0.0f, 1.0f) : 0.0f;
						a_outCX = k0.x + (k1.x - k0.x) * t;
						a_outCY = k0.y + (k1.y - k0.y) * t;
						return;
					}
				}
				a_outCX = bindSpineKnots.back().x;
				a_outCY = bindSpineKnots.back().y;
			};

			constexpr std::size_t kRows = Physics::TorsoSurfaceGrid::kZRows;
			constexpr std::size_t kCols = Physics::TorsoSurfaceGrid::kThetaCols;
			constexpr float       kPi = 3.14159265358979323846f;
			constexpr float       kTwoPi = 6.28318530717958647692f;

			std::vector<Math::Vec3>       torsoPts;
			torsoPts.reserve(8192);
			std::array<RobustMaxTracker, kRows> rowFwdMax{};
			std::array<RobustMaxTracker, kRows> rowBackMax{};
			RobustMaxTracker              neckRad;
			RobustMaxTracker              lShldHalfY, rShldHalfY;
			RobustMaxTracker              lShldTopDz, rShldTopDz;
			std::vector<Math::Vec3>       lPauldPts, rPauldPts;
			RobustMaxTracker              lPauldTopZ, rPauldTopZ;
			RobustMaxTracker              lArmRad, rArmRad;
			std::vector<Math::Vec3>       lForePts, rForePts;
			RobustMaxTracker              lForeRad, rForeRad;
			RobustMaxTracker              lBreastRad, rBreastRad;
			Math::Vec3                    lBreastSum{}, rBreastSum{};
			std::uint32_t                 lBreastCnt = 0, rBreastCnt = 0;

			const bool skelHasLBreast = (a_bones.bones[kLBreast].get() != nullptr) && hasBoneToBind[kLBreast];
			const bool skelHasRBreast = (a_bones.bones[kRBreast].get() != nullptr) && hasBoneToBind[kRBreast];

			auto classifyGeometricFallback = [&](const Math::Vec3& a_pt) noexcept -> BodyBoneGroup {
				if (a_pt.z > 4.5f || a_pt.z < -52.0f) {
					return BodyBoneGroup::kDrop;
				}
				if (hasBoneToBind[kLUpperArm] && a_pt.x < -shoulderHalfSpan * 0.85f) {
					if (hasBoneToBind[kLForearm] && a_pt.z < bindBonePos[kLForearm].z + 3.0f) {
						return BodyBoneGroup::kLForearm;
					}
					return BodyBoneGroup::kLUpperArm;
				}
				if (hasBoneToBind[kRUpperArm] && a_pt.x > shoulderHalfSpan * 0.85f) {
					if (hasBoneToBind[kRForearm] && a_pt.z < bindBonePos[kRForearm].z + 3.0f) {
						return BodyBoneGroup::kRForearm;
					}
					return BodyBoneGroup::kRUpperArm;
				}
				return BodyBoneGroup::kTorso;
			};

			auto accumulateSample = [&](const Math::Vec3& a_pt, BodyBoneGroup a_grp) {
				if (!a_pt.IsFinite() || a_pt.z > 5.0f || a_pt.z < -54.0f) {
					return;
				}
				if (a_pt.x * a_pt.x + a_pt.y * a_pt.y > 1024.0f) {
					return;
				}
				if (a_grp == BodyBoneGroup::kUnknown) {
					a_grp = classifyGeometricFallback(a_pt);
				}
				if (a_grp == BodyBoneGroup::kDrop) {
					return;
				}

				const float clavMaxX = (a_pt.y < -1.0f) ? (shoulderHalfSpan * 0.90f) : (shoulderHalfSpan * 0.80f);
				const bool  contributeToTorso =
					(a_grp == BodyBoneGroup::kTorso) ||
					(a_grp == BodyBoneGroup::kLBreast) ||
					(a_grp == BodyBoneGroup::kRBreast) ||
					((a_grp == BodyBoneGroup::kLClavicle || a_grp == BodyBoneGroup::kRClavicle) &&
					 std::abs(a_pt.x) < clavMaxX);

				if (contributeToTorso) {
					// Never let front-of-neck/chin vertices intrude into face/bangs zone
					if (a_pt.z <= 3.5f && !(a_pt.y > 1.5f && a_pt.z > -1.0f)) {
						float cx = 0.0f, cy = 0.0f;
						evalBindSpineCenter(a_pt.z, cx, cy);
						const float dx = a_pt.x - cx;
						const float dy = a_pt.y - cy;
						const float rSpine = std::hypot(dx, dy);
						if (rSpine <= 25.0f) {
							const float fz = (a_pt.z - Physics::TorsoSurfaceGrid::kZMin) / Physics::TorsoSurfaceGrid::kZStep;
							if (fz >= -0.5f && fz <= static_cast<float>(kRows) - 0.5f) {
								const auto row = static_cast<std::size_t>(std::clamp(std::lround(fz), 0L, static_cast<long>(kRows - 1)));
								torsoPts.push_back(a_pt);
								if (dy > 0.0f) {
									rowFwdMax[row].Add(dy);
								} else if (dy < 0.0f) {
									rowBackMax[row].Add(-dy);
								}
								++profile.torsoSamples;
							}
							// True neck band above collarbones/trapezius (covers both slim & heavy female neck seams)
							if (a_pt.z >= -1.8f && a_pt.z <= 2.2f && rSpine >= 1.2f && rSpine <= 5.0f) {
								neckRad.Add(rSpine);
							}
						}
					}
				}

				if (a_grp == BodyBoneGroup::kLBreast && skelHasLBreast && a_pt.x <= 1.5f) {
					const Math::Vec3 d = a_pt - bindBonePos[kLBreast];
					const float      len = d.Length();
					if (len <= 14.0f) {
						lBreastRad.Add(len);
						lBreastSum += d;
						++lBreastCnt;
					}
				} else if (a_grp == BodyBoneGroup::kRBreast && skelHasRBreast && a_pt.x >= -1.5f) {
					const Math::Vec3 d = a_pt - bindBonePos[kRBreast];
					const float      len = d.Length();
					if (len <= 14.0f) {
						rBreastRad.Add(len);
						rBreastSum += d;
						++rBreastCnt;
					}
				}

				if ((a_grp == BodyBoneGroup::kLClavicle || a_grp == BodyBoneGroup::kLUpperArm) &&
				    hasBoneToBind[kLUpperArm] && a_pt.x < 1.5f) {
					++profile.limbSamples;
					const float armZ = bindBonePos[kLUpperArm].z;
					if (hasBoneToBind[kLClavicle] && a_pt.z >= armZ - 1.5f) {
						float       t = 0.0f;
						const float d = PointToSegmentDistAndT(a_pt, bindBonePos[kLClavicle], bindBonePos[kLUpperArm], t);
						const Math::Vec3 segPt = bindBonePos[kLClavicle] +
						                         (bindBonePos[kLUpperArm] - bindBonePos[kLClavicle]) * std::clamp(t, 0.0f, 1.0f);
						const float absDy = std::abs(a_pt.y - segPt.y);
						const float dz = a_pt.z - segPt.z;
						if (t >= 0.20f && t <= 0.92f && absDy <= 4.5f && d <= 6.5f) {
							if (dz >= -2.0f && dz <= 6.5f) {
								lShldHalfY.Add(absDy);
							}
							if (dz > 0.0f && dz <= 6.5f && absDy <= 3.5f) {
								lShldTopDz.Add(dz);
							}
						}
					}
					// Pauldron/Deltoid dome: strictly UpperArm or outer-edge clavicle (NEVER inner collarbone near neck!)
					const bool isOuterDeltoid =
						(a_grp == BodyBoneGroup::kLUpperArm) || (a_pt.x <= -shoulderHalfSpan * 0.82f);
					if (isOuterDeltoid) {
						const Math::Vec3 relJoint = a_pt - bindBonePos[kLUpperArm];
						if (relJoint.z >= -2.0f && relJoint.z <= 6.5f &&
						    relJoint.x <= 2.0f && relJoint.LengthSq() <= 100.0f) {
							lPauldPts.push_back(relJoint);
							if (relJoint.z > 0.0f) {
								lPauldTopZ.Add(relJoint.z);
							}
						}
					}
					// Upper arm shaft strictly below armpit/chest bleed
					if (a_grp == BodyBoneGroup::kLUpperArm && hasBoneToBind[kLForearm] && a_pt.x < -shoulderHalfSpan * 0.65f) {
						float       t = 0.0f;
						const float d = PointToSegmentDistAndT(a_pt, bindBonePos[kLUpperArm], bindBonePos[kLForearm], t);
						if (t >= 0.25f && t <= 0.80f && d <= 7.0f) {
							lArmRad.Add(d);
						}
					}
				} else if ((a_grp == BodyBoneGroup::kRClavicle || a_grp == BodyBoneGroup::kRUpperArm) &&
				           hasBoneToBind[kRUpperArm] && a_pt.x > -1.5f) {
					++profile.limbSamples;
					const float armZ = bindBonePos[kRUpperArm].z;
					if (hasBoneToBind[kRClavicle] && a_pt.z >= armZ - 1.5f) {
						float       t = 0.0f;
						const float d = PointToSegmentDistAndT(a_pt, bindBonePos[kRClavicle], bindBonePos[kRUpperArm], t);
						const Math::Vec3 segPt = bindBonePos[kRClavicle] +
						                         (bindBonePos[kRUpperArm] - bindBonePos[kRClavicle]) * std::clamp(t, 0.0f, 1.0f);
						const float absDy = std::abs(a_pt.y - segPt.y);
						const float dz = a_pt.z - segPt.z;
						if (t >= 0.20f && t <= 0.92f && absDy <= 4.5f && d <= 6.5f) {
							if (dz >= -2.0f && dz <= 6.5f) {
								rShldHalfY.Add(absDy);
							}
							if (dz > 0.0f && dz <= 6.5f && absDy <= 3.5f) {
								rShldTopDz.Add(dz);
							}
						}
					}
					const bool isOuterDeltoid =
						(a_grp == BodyBoneGroup::kRUpperArm) || (a_pt.x >= shoulderHalfSpan * 0.82f);
					if (isOuterDeltoid) {
						const Math::Vec3 relJoint = a_pt - bindBonePos[kRUpperArm];
						if (relJoint.z >= -2.0f && relJoint.z <= 6.5f &&
						    relJoint.x >= -2.0f && relJoint.LengthSq() <= 100.0f) {
							rPauldPts.push_back(relJoint);
							if (relJoint.z > 0.0f) {
								rPauldTopZ.Add(relJoint.z);
							}
						}
					}
					if (a_grp == BodyBoneGroup::kRUpperArm && hasBoneToBind[kRForearm] && a_pt.x > shoulderHalfSpan * 0.65f) {
						float       t = 0.0f;
						const float d = PointToSegmentDistAndT(a_pt, bindBonePos[kRUpperArm], bindBonePos[kRForearm], t);
						if (t >= 0.25f && t <= 0.80f && d <= 7.0f) {
							rArmRad.Add(d);
						}
					}
				} else if (a_grp == BodyBoneGroup::kLForearm && hasBoneToBind[kLUpperArm] && hasBoneToBind[kLForearm] && a_pt.x < 0.0f) {
					++profile.limbSamples;
					if (hasBindLHand) {
						float       t = 0.0f;
						const float d = PointToSegmentDistAndT(a_pt, bindBonePos[kLForearm], bindLHandPos, t);
						if (t >= 0.08f && t <= 0.65f && d <= 5.5f) {
							lForeRad.Add(d);
						}
					} else if ((a_pt - bindBonePos[kLForearm]).LengthSq() <= 400.0f) {
						lForePts.push_back(a_pt);
					}
				} else if (a_grp == BodyBoneGroup::kRForearm && hasBoneToBind[kRUpperArm] && hasBoneToBind[kRForearm] && a_pt.x > 0.0f) {
					++profile.limbSamples;
					if (hasBindRHand) {
						float       t = 0.0f;
						const float d = PointToSegmentDistAndT(a_pt, bindBonePos[kRForearm], bindRHandPos, t);
						if (t >= 0.08f && t <= 0.65f && d <= 5.5f) {
							rForeRad.Add(d);
						}
					} else if ((a_pt - bindBonePos[kRForearm]).LengthSq() <= 400.0f) {
						rForePts.push_back(a_pt);
					}
				}
			};

			for (const auto& sm : shapeMaps) {
				Math::Transform shapeToBind{};
				bool            aligned = false;
				for (const auto aid : kAnchorPriority) {
					if (sm.hasBone[aid] && hasBoneToBind[aid]) {
						shapeToBind = boneToBindTorso[aid].Compose(sm.skinToBone[aid]);
						aligned = true;
						break;
					}
				}
				if (!aligned) {
					continue;
				}

				auto*       geom = sm.geom;
				const auto& geomData = geom->GetGeometryRuntimeData();
				const auto* skinInst = geomData.skinInstance.get();
				const auto* skinData = skinInst ? skinInst->skinData.get() : nullptr;
				const auto* skinPart = skinInst ? skinInst->skinPartition.get() : nullptr;
				if (!skinInst || !skinData) {
					continue;
				}

				// Optional NiSkinData global dominant bone array (partition-independent when available)
				std::vector<BodyBoneGroup> skinDataDomGroup;
				std::vector<float>         skinDataBestW;
				bool                       hasSkinDataWeights = false;

				auto buildSkinDataWeights = [&](std::uint32_t a_vertCount) {
					if (hasSkinDataWeights || a_vertCount == 0) {
						return;
					}
					const std::uint32_t bc = (std::min)(skinData->GetBoneCount(), static_cast<std::uint32_t>(sm.boneGroups.size()));
					for (std::uint32_t b = 0; b < bc; ++b) {
						const auto*         vd = skinData->GetBoneDataBoneVertData(b);
						const std::uint16_t bv = skinData->GetBoneDataVerts(b);
						if (!vd || bv == 0) {
							continue;
						}
						if (!hasSkinDataWeights) {
							skinDataDomGroup.assign(a_vertCount, BodyBoneGroup::kUnknown);
							skinDataBestW.assign(a_vertCount, 0.0f);
							hasSkinDataWeights = true;
						}
						const BodyBoneGroup grp = sm.boneGroups[b];
						for (std::uint16_t k = 0; k < bv; ++k) {
							const std::uint16_t vIdx = vd[k].vert;
							if (vIdx < a_vertCount && vd[k].weight > skinDataBestW[vIdx]) {
								skinDataBestW[vIdx] = vd[k].weight;
								skinDataDomGroup[vIdx] = grp;
							}
						}
					}
				};

				bool extractedAnyFromShape = false;

				// Path A: BSDynamicTriShape (e.g. RaceMenu / NiOverride morphed body meshes)
				if (auto* dynShape = geom->AsDynamicTriShape()) {
					const auto vertCount = dynShape->GetTrishapeRuntimeData().vertexCount;
					auto&      dynData = dynShape->GetDynamicTrishapeRuntimeData();
					std::vector<Math::Vec3> dynVerts;
					{
						RE::BSSpinLockGuard locker(dynData.lock);
						if (dynData.dynamicData && vertCount > 0 &&
						    dynData.dataSize >= static_cast<std::uint32_t>(vertCount) * 16u) {
							dynVerts.resize(vertCount);
							const auto* floats = static_cast<const float*>(dynData.dynamicData);
							for (std::uint32_t v = 0; v < vertCount; ++v) {
								dynVerts[v] = shapeToBind.ApplyPoint({ floats[v * 4 + 0], floats[v * 4 + 1], floats[v * 4 + 2] });
							}
						}
					}
					if (!dynVerts.empty()) {
						buildSkinDataWeights(vertCount);
						for (std::uint32_t v = 0; v < vertCount; ++v) {
							const BodyBoneGroup grp = hasSkinDataWeights ? skinDataDomGroup[v] : BodyBoneGroup::kUnknown;
							accumulateSample(dynVerts[v], grp);
						}
						profile.extractedVerts += vertCount;
						extractedAnyFromShape = true;
					}
				}

				// Path B: Standard BSTriShape partitions / rendererData (99% of bodies & armors)
				// Decodes each unique TriShape VB once, then classifies each partition's vertices with THAT partition's bone palette
				if (!extractedAnyFromShape) {
					struct DecodedVB
					{
						std::uint32_t              vertCount{ 0 };
						std::vector<Math::Vec3>    bindVerts;
						std::vector<std::uint8_t>  validVert;
						std::vector<std::uint8_t>  rawDomBoneIdx;  // 0xFF = none
						std::vector<BodyBoneGroup> vertGroups;
						std::vector<std::uint8_t>  vertAccumulated;
						bool                       rawIndexProcessed{ false };
					};

					std::unordered_map<const RE::BSGraphics::TriShape*, DecodedVB> decodedVBs;

					auto getOrDecodeVB = [&](const RE::BSGraphics::TriShape* a_td, std::uint16_t a_partVerts) -> DecodedVB* {
						if (!a_td || !a_td->rawVertexData) {
							return nullptr;
						}
						if (const auto it = decodedVBs.find(a_td); it != decodedVBs.end()) {
							return &it->second;
						}

						auto          vdesc = a_td->vertexDesc;
						std::uint32_t actualStride = vdesc.GetSize();
						std::uint32_t vbBytes = 0;
						if (a_td->vertexBuffer) {
							REX::W32::D3D11_BUFFER_DESC vbDesc{};
							reinterpret_cast<REX::W32::ID3D11Buffer*>(a_td->vertexBuffer)->GetDesc(&vbDesc);
							vbBytes = vbDesc.byteWidth;
						}
						std::uint32_t vertCount = (skinPart && skinPart->vertexCount > 0)
						                              ? skinPart->vertexCount
						                              : static_cast<std::uint32_t>(a_partVerts);
						if (vertCount == 0 && actualStride > 0 && vbBytes > 0) {
							vertCount = vbBytes / actualStride;
						}
						if (vertCount > 0 && vbBytes > 0 && (vbBytes % vertCount) == 0) {
							actualStride = vbBytes / vertCount;
						}
						if (vertCount == 0 || vertCount > 200000 || actualStride < 6) {
							return nullptr;
						}

						const std::uint32_t posOff = vdesc.GetAttributeOffset(RE::BSGraphics::Vertex::VA_POSITION);
						const std::uint32_t posByteWidth = ComputePositionByteWidth(vdesc, actualStride);
						const bool          isFloatPos =
							vdesc.HasFlag(RE::BSGraphics::Vertex::VF_FULLPREC) ||
							vdesc.HasFlag(RE::BSGraphics::Vertex::VF_SKINNED) ||
							posByteWidth >= 12;
						if ((isFloatPos && posOff + 12 > actualStride) || (!isFloatPos && posOff + 6 > actualStride)) {
							return nullptr;
						}

						const bool          hasSkinAttr = vdesc.HasFlag(RE::BSGraphics::Vertex::VF_SKINNED);
						const std::uint32_t skinOff = hasSkinAttr
						                                  ? vdesc.GetAttributeOffset(RE::BSGraphics::Vertex::VA_SKINNING)
						                                  : actualStride;
						const bool          canReadSkinAttr = hasSkinAttr && (skinOff + 12 <= actualStride);

						buildSkinDataWeights(vertCount);

						DecodedVB vb;
						vb.vertCount = vertCount;
						vb.bindVerts.resize(vertCount);
						vb.validVert.assign(vertCount, 0);
						vb.rawDomBoneIdx.assign(vertCount, 0xFFu);
						vb.vertGroups.assign(vertCount, BodyBoneGroup::kUnknown);
						vb.vertAccumulated.assign(vertCount, 0);

						const auto* vtxBase = a_td->rawVertexData;
						for (std::uint32_t v = 0; v < vertCount; ++v) {
							const auto* vp = vtxBase + static_cast<std::size_t>(v) * actualStride;
							const auto* pp = vp + posOff;
							float       x = 0.0f, y = 0.0f, z = 0.0f;
							if (isFloatPos) {
								std::memcpy(&x, pp + 0, sizeof(float));
								std::memcpy(&y, pp + 4, sizeof(float));
								std::memcpy(&z, pp + 8, sizeof(float));
							} else {
								std::uint16_t hx = 0, hy = 0, hz = 0;
								std::memcpy(&hx, pp + 0, sizeof(std::uint16_t));
								std::memcpy(&hy, pp + 2, sizeof(std::uint16_t));
								std::memcpy(&hz, pp + 4, sizeof(std::uint16_t));
								x = HalfToFloat(hx);
								y = HalfToFloat(hy);
								z = HalfToFloat(hz);
							}
							if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
								continue;
							}
							const Math::Vec3 pt = shapeToBind.ApplyPoint({ x, y, z });
							if (!pt.IsFinite()) {
								continue;
							}
							vb.bindVerts[v] = pt;
							vb.validVert[v] = 1;

							if (canReadSkinAttr) {
								const auto* sp = vp + skinOff;
								float       bestW = 0.0f;
								int         bestK = -1;
								for (int k = 0; k < 4; ++k) {
									std::uint16_t hw = 0;
									std::memcpy(&hw, sp + k * 2, sizeof(std::uint16_t));
									const float w = HalfToFloat(hw);
									if (std::isfinite(w) && w > bestW && w <= 1.05f) {
										bestW = w;
										bestK = k;
									}
								}
								if (bestK >= 0 && bestW > 0.05f) {
									vb.rawDomBoneIdx[v] = sp[8 + bestK];
								}
							}
						}

						profile.extractedVerts += vertCount;
						extractedAnyFromShape = true;
						auto [insIt, _] = decodedVBs.emplace(a_td, std::move(vb));
						return &insIt->second;
					};

					auto resolveGroup = [&](
											const DecodedVB&     a_vb,
											std::uint32_t        a_v,
											const std::uint16_t* a_partBones,
											std::uint16_t        a_numPartBones,
											BodyBoneGroup        a_overrideGrp) -> BodyBoneGroup {
						if (hasSkinDataWeights && a_v < skinDataDomGroup.size() && skinDataDomGroup[a_v] != BodyBoneGroup::kUnknown) {
							return skinDataDomGroup[a_v];
						}
						if (a_overrideGrp != BodyBoneGroup::kUnknown) {
							return a_overrideGrp;
						}
						const std::uint8_t rawIdx = a_vb.rawDomBoneIdx[a_v];
						if (rawIdx != 0xFFu) {
							if (a_partBones && a_numPartBones > 0) {
								if (rawIdx < a_numPartBones) {
									const std::uint32_t globalIdx = static_cast<std::uint32_t>(a_partBones[rawIdx]);
									if (globalIdx < sm.boneGroups.size()) {
										return sm.boneGroups[globalIdx];
									}
								}
							} else if (static_cast<std::size_t>(rawIdx) < sm.boneGroups.size()) {
								return sm.boneGroups[rawIdx];
							}
						}
						return BodyBoneGroup::kUnknown;
					};

					auto processPartition = [&](
												const RE::BSGraphics::TriShape* a_td,
												const std::uint16_t*            a_partBones,
												std::uint16_t                   a_numPartBones,
												const float*                    a_partWeights,
												const std::uint8_t*             a_bonePalette,
												std::uint16_t                   a_bonesPerVert,
												const std::uint16_t*            a_triList,
												const std::uint16_t*            a_vertexMap,
												std::uint16_t                   a_partVerts,
												std::uint16_t                   a_partTris,
												bool                            a_singlePartition) {
						auto* vb = getOrDecodeVB(a_td, a_partVerts);
						if (!vb || vb->vertCount == 0) {
							return;
						}
						const std::uint32_t vertCount = vb->vertCount;

						// Determine partition's own triangle list (preferring per-partition triList over shared rawIndexData)
						const std::uint16_t* idxPtr = nullptr;
						std::uint32_t        triCount = 0;
						bool                 useVertexMap = false;
						if (a_triList && a_partTris > 0) {
							idxPtr = a_triList;
							triCount = a_partTris;
							if (a_vertexMap && a_partVerts > 0 && vertCount > a_partVerts) {
								bool allInPart = true;
								for (std::uint32_t k = 0; k < triCount * 3u; ++k) {
									if (idxPtr[k] >= a_partVerts) {
										allInPart = false;
										break;
									}
								}
								useVertexMap = allInPart;
							}
						} else if (a_td->rawIndexData && !vb->rawIndexProcessed) {
							idxPtr = a_td->rawIndexData;
							triCount = a_partTris;
							if (a_td->indexBuffer) {
								REX::W32::D3D11_BUFFER_DESC ibDesc{};
								reinterpret_cast<REX::W32::ID3D11Buffer*>(a_td->indexBuffer)->GetDesc(&ibDesc);
								if (ibDesc.byteWidth >= 6) {
									triCount = ibDesc.byteWidth / (sizeof(std::uint16_t) * 3);
								}
							}
							vb->rawIndexProcessed = true;
						}

						auto visitVert = [&](std::uint32_t a_v, BodyBoneGroup a_overrideGrp) {
							if (a_v >= vertCount || !vb->validVert[a_v] || vb->vertAccumulated[a_v]) {
								return;
							}
							const BodyBoneGroup grp = resolveGroup(*vb, a_v, a_partBones, a_numPartBones, a_overrideGrp);
							vb->vertGroups[a_v] = grp;
							vb->vertAccumulated[a_v] = 1;
							accumulateSample(vb->bindVerts[a_v], grp);
						};

						// 1. Classify partition vertices via explicit vertexMap (and optional part.weights/bonePalette)
						if (a_vertexMap && a_partVerts > 0) {
							for (std::uint16_t pv = 0; pv < a_partVerts; ++pv) {
								const std::uint32_t v = a_vertexMap[pv];
								BodyBoneGroup       wGrp = BodyBoneGroup::kUnknown;
								if (a_partWeights && a_partBones && a_bonesPerVert > 0) {
									float        bestW = 0.05f;
									std::int32_t bestB = -1;
									for (std::uint16_t k = 0; k < a_bonesPerVert; ++k) {
										const std::size_t off = static_cast<std::size_t>(pv) * a_bonesPerVert + k;
										const float       w = a_partWeights[off];
										if (w > bestW) {
											bestW = w;
											const std::uint32_t localB = a_bonePalette ? a_bonePalette[off] : k;
											if (localB < a_numPartBones) {
												bestB = static_cast<std::int32_t>(a_partBones[localB]);
											}
										}
									}
									if (bestB >= 0 && static_cast<std::size_t>(bestB) < sm.boneGroups.size()) {
										wGrp = sm.boneGroups[static_cast<std::size_t>(bestB)];
									}
								}
								visitVert(v, wGrp);
							}
						}

						// 2. Classify vertices referenced by this partition's triangles and sample large triangle interiors
						if (idxPtr && triCount > 0 && triCount <= 250000) {
							for (std::uint32_t t = 0; t < triCount; ++t) {
								const std::uint16_t r0 = idxPtr[t * 3 + 0];
								const std::uint16_t r1 = idxPtr[t * 3 + 1];
								const std::uint16_t r2 = idxPtr[t * 3 + 2];
								const std::uint32_t i0 = useVertexMap ? a_vertexMap[r0] : r0;
								const std::uint32_t i1 = useVertexMap ? a_vertexMap[r1] : r1;
								const std::uint32_t i2 = useVertexMap ? a_vertexMap[r2] : r2;
								if (i0 >= vertCount || i1 >= vertCount || i2 >= vertCount) {
									continue;
								}
								visitVert(i0, BodyBoneGroup::kUnknown);
								visitVert(i1, BodyBoneGroup::kUnknown);
								visitVert(i2, BodyBoneGroup::kUnknown);
								if (!vb->validVert[i0] || !vb->validVert[i1] || !vb->validVert[i2]) {
									continue;
								}
								const BodyBoneGroup g0 = vb->vertGroups[i0];
								if (g0 == BodyBoneGroup::kDrop && vb->vertGroups[i1] == BodyBoneGroup::kDrop && vb->vertGroups[i2] == BodyBoneGroup::kDrop) {
									continue;
								}
								const auto& p0 = vb->bindVerts[i0];
								const auto& p1 = vb->bindVerts[i1];
								const auto& p2 = vb->bindVerts[i2];
								const float e01 = (p1 - p0).LengthSq();
								const float e12 = (p2 - p1).LengthSq();
								const float e20 = (p0 - p2).LengthSq();
								if (e01 > 4.0f || e12 > 4.0f || e20 > 4.0f) {
									const BodyBoneGroup triGrp = (g0 != BodyBoneGroup::kDrop)
									                                 ? g0
									                                 : ((vb->vertGroups[i1] != BodyBoneGroup::kDrop) ? vb->vertGroups[i1] : vb->vertGroups[i2]);
									accumulateSample((p0 + p1 + p2) * (1.0f / 3.0f), triGrp);
									if (e01 > 4.0f) accumulateSample((p0 + p1) * 0.5f, triGrp);
									if (e12 > 4.0f) accumulateSample((p1 + p2) * 0.5f, triGrp);
									if (e20 > 4.0f) accumulateSample((p2 + p0) * 0.5f, triGrp);
								}
							}
						} else if (a_singlePartition) {
							for (std::uint32_t v = 0; v < vertCount; ++v) {
								visitVert(v, BodyBoneGroup::kUnknown);
							}
						}
					};

					if (skinPart && skinPart->partitions.data() && skinPart->numPartitions > 0) {
						const auto*                   parts = skinPart->partitions.data();
						const std::uint32_t           numParts = (std::min)(skinPart->numPartitions, 256u);
						const RE::BSGraphics::TriShape* fallbackTD = nullptr;
						for (std::uint32_t p = 0; p < numParts; ++p) {
							if (parts[p].buffData && parts[p].buffData->rawVertexData) {
								fallbackTD = parts[p].buffData;
								break;
							}
						}
						for (std::uint32_t p = 0; p < numParts; ++p) {
							const auto&                     part = parts[p];
							const RE::BSGraphics::TriShape* td = (part.buffData && part.buffData->rawVertexData) ? part.buffData : fallbackTD;
							processPartition(
								td,
								part.bones,
								part.numBones,
								part.weights,
								part.bonePalette,
								part.bonesPerVertex,
								part.triList,
								part.vertexMap,
								part.vertices,
								part.triangles,
								numParts == 1);
						}
					}
					if (!extractedAnyFromShape && geomData.rendererData) {
						std::uint16_t tsVerts = 0, tsTris = 0;
						if (auto* tri = geom->AsTriShape()) {
							tsVerts = tri->GetTrishapeRuntimeData().vertexCount;
							tsTris = tri->GetTrishapeRuntimeData().triangleCount;
						}
						processPartition(geomData.rendererData, nullptr, 0, nullptr, nullptr, 0, nullptr, nullptr, tsVerts, tsTris, true);
					}

					// Safety net: accumulate any remaining valid vertices not hit by any partition index list using skinData or geometric fallback
					for (auto& [_, vb] : decodedVBs) {
						for (std::uint32_t v = 0; v < vb.vertCount; ++v) {
							if (vb.validVert[v] && !vb.vertAccumulated[v]) {
								const BodyBoneGroup grp = (hasSkinDataWeights && v < skinDataDomGroup.size())
								                              ? skinDataDomGroup[v]
								                              : BodyBoneGroup::kUnknown;
								vb.vertGroups[v] = grp;
								vb.vertAccumulated[v] = 1;
								accumulateSample(vb.bindVerts[v], grp);
							}
						}
					}
				}

				if (extractedAnyFromShape) {
					++profile.extractedShapes;
				}
			}

			// Finalize fitted limb/shoulder/pauldron/neck/breast specs first so TorsoSurfaceGrid can bridge cleanly to Neck
			auto finalizeRad = [](const RobustMaxTracker& a_tr, float a_minR, float a_maxR) -> FittedCapsuleSpec {
				FittedCapsuleSpec s;
				if (a_tr.count >= 6) {
					s.radius = std::clamp(a_tr.EstimateOuter(), a_minR, a_maxR);
					s.valid = true;
				}
				return s;
			};

			// Compute true forearm shaft thickness when Hand bone is absent from body NIF (estimate axis from forearm verts)
			auto fitForearmFromPts = [&](const std::vector<Math::Vec3>& a_pts, const Math::Vec3& a_elbowPos, RobustMaxTracker& a_rad) {
				if (a_pts.size() < 12) {
					return;
				}
				Math::Vec3 meanPos{};
				for (const auto& p : a_pts) {
					meanPos += p;
				}
				meanPos = meanPos * (1.0f / static_cast<float>(a_pts.size()));
				const Math::Vec3 axis = meanPos - a_elbowPos;
				const float      axisLen = axis.Length();
				if (axisLen < 2.0f) {
					return;
				}
				const Math::Vec3 endPos = a_elbowPos + axis * 2.0f;
				for (const auto& p : a_pts) {
					float       t = 0.0f;
					const float d = PointToSegmentDistAndT(p, a_elbowPos, endPos, t);
					if (t >= 0.05f && t <= 0.75f && d <= 5.5f) {
						a_rad.Add(d);
					}
				}
			};
			if (!hasBindLHand && hasBoneToBind[kLForearm]) {
				fitForearmFromPts(lForePts, bindBonePos[kLForearm], lForeRad);
			}
			if (!hasBindRHand && hasBoneToBind[kRForearm]) {
				fitForearmFromPts(rForePts, bindBonePos[kRForearm], rForeRad);
			}

			// Top-aligned shoulder capsules: cap radius tightly to front/back shoulder width and place centerline
			// so the TOP of the capsule kisses the exact measured shoulder skin / armor ridge (never floating above it!)
			const float shldMaxR = profile.hasEquippedBodyArmor ? 4.2f : 3.0f;
			auto finalizeShoulder = [&](const RobustMaxTracker& a_halfY, const RobustMaxTracker& a_topDz) -> FittedCapsuleSpec {
				FittedCapsuleSpec s;
				if (a_halfY.count >= 8) {
					s.radius = std::clamp(a_halfY.EstimateOuter() * 0.90f, 2.2f, shldMaxR);
					const float topDz = (a_topDz.count >= 6) ? std::clamp(a_topDz.EstimateOuter(), 0.8f, 5.5f) : (s.radius * 0.65f);
					s.upOffset = std::clamp(topDz - s.radius, -2.5f, 1.5f);
					s.valid = true;
				}
				return s;
			};

			profile.neck = finalizeRad(neckRad, 2.6f, 5.0f);
			profile.lShoulder = finalizeShoulder(lShldHalfY, lShldTopDz);
			profile.rShoulder = finalizeShoulder(rShldHalfY, rShldTopDz);
			profile.lUpperArm = finalizeRad(lArmRad, 2.6f, profile.hasEquippedBodyArmor ? 6.5f : 4.2f);
			profile.rUpperArm = finalizeRad(rArmRad, 2.6f, profile.hasEquippedBodyArmor ? 6.5f : 4.2f);
			profile.lForearm = finalizeRad(lForeRad, 2.2f, profile.hasEquippedBodyArmor ? 5.2f : 3.5f);
			profile.rForearm = finalizeRad(rForeRad, 2.2f, profile.hasEquippedBodyArmor ? 5.2f : 3.5f);

			// Pauldron/deltoid domes measured around their actual vertex centroid and top-clamped to real mesh height
			auto finalizePauldron = [&](const std::vector<Math::Vec3>& a_pts, const RobustMaxTracker& a_topZ, float a_outSign) -> FittedCapsuleSpec {
				FittedCapsuleSpec s;
				if (a_pts.size() < 12) {
					return s;
				}
				Math::Vec3 meanOff{};
				for (const auto& p : a_pts) {
					meanOff += p;
				}
				meanOff = meanOff * (1.0f / static_cast<float>(a_pts.size()));
				const Math::Vec3 centerOff{
					std::clamp(meanOff.x * 0.40f, -2.5f, 2.5f),
					std::clamp(meanOff.y * 0.40f, -1.5f, 1.5f),
					std::clamp(meanOff.z * 0.40f, -1.0f, 2.0f)
				};
				RobustMaxTracker cenRad;
				for (const auto& p : a_pts) {
					cenRad.Add((p - centerOff).Length());
				}
				const float maxR = profile.hasEquippedBodyArmor ? 7.5f : 3.8f;
				s.radius = std::clamp(cenRad.EstimateOuter() * 0.88f, 2.6f, maxR);
				s.outOffset = std::clamp(a_outSign * centerOff.x, -1.0f, 2.5f);
				s.fwdOffset = centerOff.y;
				float upOff = centerOff.z;
				if (a_topZ.count >= 6) {
					const float maxTop = a_topZ.EstimateOuter() + 0.10f;
					if (upOff + s.radius > maxTop) {
						upOff = std::clamp(maxTop - s.radius, -2.5f, 2.0f);
					}
				}
				s.upOffset = upOff;
				s.valid = true;
				return s;
			};

			profile.lPauldron = finalizePauldron(lPauldPts, lPauldTopZ, -1.0f);
			profile.rPauldron = finalizePauldron(rPauldPts, rPauldTopZ, 1.0f);

			if (lBreastRad.count >= 8) {
				const Math::Vec3 meanOff = lBreastSum * (1.0f / static_cast<float>(lBreastCnt));
				profile.lBreast.valid = true;
				profile.lBreast.radius = std::clamp(lBreastRad.EstimateOuter() * 0.90f, 3.0f, 10.0f);
				profile.lBreast.fwdOffset = std::clamp(meanOff.y * 0.55f, 0.0f, 5.0f);
				profile.lBreast.upOffset = std::clamp(meanOff.z * 0.40f, -3.0f, 2.0f);
			}
			if (rBreastRad.count >= 8) {
				const Math::Vec3 meanOff = rBreastSum * (1.0f / static_cast<float>(rBreastCnt));
				profile.rBreast.valid = true;
				profile.rBreast.radius = std::clamp(rBreastRad.EstimateOuter() * 0.90f, 3.0f, 10.0f);
				profile.rBreast.fwdOffset = std::clamp(meanOff.y * 0.55f, 0.0f, 5.0f);
				profile.rBreast.upOffset = std::clamp(meanOff.z * 0.40f, -3.0f, 2.0f);
			}

			// Finalize TorsoSurfaceGrid centered on the TRUE geometric center of each torso slice (front/back midpoint),
			// eliminating polar singularity on the back where Spine2/Spine1 sit only ~1.4-2.2u from the back skin!
			auto& grid = profile.torsoGrid;
			grid.radii.fill(0.0f);
			grid.spineFwdOffset.fill(0.0f);

			std::array<bool, kRows> rowHasExtent{};
			for (std::size_t r = 0; r < kRows; ++r) {
				const float zRow = Physics::TorsoSurfaceGrid::kZMin + static_cast<float>(r) * Physics::TorsoSurfaceGrid::kZStep;
				if (zRow >= -1.0f) {
					grid.spineFwdOffset[r] = 0.0f;
					continue;
				}
				if (rowFwdMax[r].count >= 4 && rowBackMax[r].count >= 4) {
					const float fExt = rowFwdMax[r].EstimateOuter();
					const float bExt = rowBackMax[r].EstimateOuter();
					// Midpoint forward of spine so frontR ~= backR ~= (fExt + bExt)/2
					const float neckBlend = std::clamp((-zRow - 1.0f) / 5.0f, 0.0f, 1.0f);
					grid.spineFwdOffset[r] = std::clamp((fExt - bExt) * 0.5f, -2.0f, 8.5f) * neckBlend;
					rowHasExtent[r] = true;
				}
			}
			// Fill any sparse row's forward offset from nearest valid neighbors and smooth vertically
			for (std::size_t r = 0; r < kRows; ++r) {
				const float zRow = Physics::TorsoSurfaceGrid::kZMin + static_cast<float>(r) * Physics::TorsoSurfaceGrid::kZStep;
				if (zRow >= -1.0f || rowHasExtent[r]) {
					continue;
				}
				std::size_t rDn = kRows, rUp = kRows;
				for (std::size_t s = r; s > 0; --s) {
					if (rowHasExtent[s - 1]) { rDn = s - 1; break; }
				}
				for (std::size_t s = r + 1; s < kRows; ++s) {
					if (rowHasExtent[s]) { rUp = s; break; }
				}
				if (rDn < kRows && rUp < kRows) {
					const float t = static_cast<float>(r - rDn) / static_cast<float>(rUp - rDn);
					grid.spineFwdOffset[r] = grid.spineFwdOffset[rDn] + (grid.spineFwdOffset[rUp] - grid.spineFwdOffset[rDn]) * t;
				} else if (rDn < kRows) {
					grid.spineFwdOffset[r] = grid.spineFwdOffset[rDn];
				} else if (rUp < kRows) {
					grid.spineFwdOffset[r] = grid.spineFwdOffset[rUp];
				}
			}
			for (int pass = 0; pass < 2; ++pass) {
				const auto prev = grid.spineFwdOffset;
				for (std::size_t r = 1; r + 1 < kRows; ++r) {
					const float zRow = Physics::TorsoSurfaceGrid::kZMin + static_cast<float>(r) * Physics::TorsoSurfaceGrid::kZStep;
					if (zRow >= -1.0f) {
						continue;
					}
					grid.spineFwdOffset[r] = prev[r - 1] * 0.25f + prev[r] * 0.50f + prev[r + 1] * 0.25f;
				}
			}

			auto evalBindTorsoFwdOffset = [&](float a_zt) noexcept -> float {
				const float fz = std::clamp((a_zt - Physics::TorsoSurfaceGrid::kZMin) / Physics::TorsoSurfaceGrid::kZStep, 0.0f, static_cast<float>(kRows - 1));
				const auto  r0 = (std::min)(static_cast<std::size_t>(fz), kRows - 1);
				const auto  r1 = (std::min)(r0 + 1, kRows - 1);
				const float tz = fz - static_cast<float>(r0);
				return grid.spineFwdOffset[r0] + (grid.spineFwdOffset[r1] - grid.spineFwdOffset[r0]) * tz;
			};

			// Pass 2: Bin all torso samples around the centered torso axis (spineX, spineY + spineFwdOffset)
			std::vector<RobustMaxTracker> gridCells(kRows * kCols);
			for (const auto& pt : torsoPts) {
				const float fz = (pt.z - Physics::TorsoSurfaceGrid::kZMin) / Physics::TorsoSurfaceGrid::kZStep;
				if (fz < -0.5f || fz > static_cast<float>(kRows) - 0.5f) {
					continue;
				}
				const auto  row = static_cast<std::size_t>(std::clamp(std::lround(fz), 0L, static_cast<long>(kRows - 1)));
				float       cx = 0.0f, cy = 0.0f;
				evalBindSpineCenter(pt.z, cx, cy);
				cy += evalBindTorsoFwdOffset(pt.z);
				const float dx = pt.x - cx;
				const float dy = pt.y - cy;
				const float r = std::hypot(dx, dy);
				if (r >= 0.5f && r <= 24.0f) {
					const float theta = std::atan2(dy, dx);
					float       u = (theta + kPi) * (static_cast<float>(kCols) / kTwoPi);
					u = u - std::floor(u / static_cast<float>(kCols)) * static_cast<float>(kCols);
					const auto col = static_cast<std::size_t>(std::floor(u + 0.5f)) % kCols;
					gridCells[row * kCols + col].Add(r);
				}
			}

			for (std::size_t r = 0; r < kRows; ++r) {
				const float zRow = Physics::TorsoSurfaceGrid::kZMin + static_cast<float>(r) * Physics::TorsoSurfaceGrid::kZStep;
				evalBindSpineCenter(zRow, grid.centerX[r], grid.centerY[r]);
				grid.centerY[r] += grid.spineFwdOffset[r];
				for (std::size_t c = 0; c < kCols; ++c) {
					grid.radii[r * kCols + c] = gridCells[r * kCols + c].EstimateOuter();
				}
			}

			std::size_t minPopRow = kRows;
			std::size_t maxPopRow = 0;
			for (std::size_t r = 0; r < kRows; ++r) {
				std::size_t popCols = 0;
				for (std::size_t c = 0; c < kCols; ++c) {
					if (grid.radii[r * kCols + c] > 0.5f) {
						++popCols;
					}
				}
				if (popCols >= 6) {
					minPopRow = (std::min)(minPopRow, r);
					maxPopRow = (std::max)(maxPopRow, r);
				}
			}

			if (minPopRow <= maxPopRow && profile.torsoSamples >= 40) {
				// 1. Angular hole fill within each populated row (up to 6 bins each side)
				for (std::size_t r = minPopRow; r <= maxPopRow; ++r) {
					auto rowCopy = std::array<float, kCols>{};
					for (std::size_t c = 0; c < kCols; ++c) {
						rowCopy[c] = grid.radii[r * kCols + c];
					}
					for (std::size_t c = 0; c < kCols; ++c) {
						if (rowCopy[c] > 0.5f) {
							continue;
						}
						int   dLeft = 0, dRight = 0;
						float vLeft = 0.0f, vRight = 0.0f;
						for (int step = 1; step <= 6; ++step) {
							const float vl = rowCopy[(c + kCols - static_cast<std::size_t>(step)) % kCols];
							if (vl > 0.5f) {
								dLeft = step;
								vLeft = vl;
								break;
							}
						}
						for (int step = 1; step <= 6; ++step) {
							const float vr = rowCopy[(c + static_cast<std::size_t>(step)) % kCols];
							if (vr > 0.5f) {
								dRight = step;
								vRight = vr;
								break;
							}
						}
						if (dLeft > 0 && dRight > 0) {
							const float t = static_cast<float>(dLeft) / static_cast<float>(dLeft + dRight);
							grid.radii[r * kCols + c] = vLeft + (vRight - vLeft) * t;
						} else if (dLeft > 0) {
							grid.radii[r * kCols + c] = vLeft;
						} else if (dRight > 0) {
							grid.radii[r * kCols + c] = vRight;
						}
					}
				}

				// 2. Vertical hole fill within [minPopRow..maxPopRow]
				for (std::size_t c = 0; c < kCols; ++c) {
					for (std::size_t r = minPopRow; r <= maxPopRow; ++r) {
						if (grid.radii[r * kCols + c] > 0.5f) {
							continue;
						}
						std::size_t rDn = kRows, rUp = kRows;
						for (std::size_t s = r; s > minPopRow; --s) {
							if (grid.radii[(s - 1) * kCols + c] > 0.5f) {
								rDn = s - 1;
								break;
							}
						}
						for (std::size_t s = r + 1; s <= maxPopRow; ++s) {
							if (grid.radii[s * kCols + c] > 0.5f) {
								rUp = s;
								break;
							}
						}
						if (rDn < kRows && rUp < kRows) {
							const float t = static_cast<float>(r - rDn) / static_cast<float>(rUp - rDn);
							grid.radii[r * kCols + c] =
								grid.radii[rDn * kCols + c] + (grid.radii[rUp * kCols + c] - grid.radii[rDn * kCols + c]) * t;
						} else if (rDn < kRows) {
							grid.radii[r * kCols + c] = grid.radii[rDn * kCols + c];
						} else if (rUp < kRows) {
							grid.radii[r * kCols + c] = grid.radii[rUp * kCols + c];
						}
					}
				}

				// 2b. Seamless upper-back / nape taper up to z_t = 0.0 when naked body seam stops below Neck
				const auto neckRow = static_cast<std::size_t>(std::clamp(
					std::lround((0.0f - Physics::TorsoSurfaceGrid::kZMin) / Physics::TorsoSurfaceGrid::kZStep),
					0L,
					static_cast<long>(kRows - 1)));
				if (maxPopRow < neckRow) {
					const float neckR = profile.neck.valid ? profile.neck.radius : 3.6f;
					const float spanRows = static_cast<float>(neckRow - maxPopRow);
					for (std::size_t r = maxPopRow + 1; r <= neckRow; ++r) {
						const float t = static_cast<float>(r - maxPopRow) / spanRows;
						for (std::size_t c = 0; c < kCols; ++c) {
							const float theta = -kPi + static_cast<float>(c) * (kTwoPi / static_cast<float>(kCols));
							// Taper back and sides smoothly to neck cylinder; keep front face/chin clear
							if (std::sin(theta) <= 0.25f) {
								const float baseR = grid.radii[maxPopRow * kCols + c];
								if (baseR > 0.5f) {
									const float targetR = (std::min)(baseR, neckR);
									const float interpR = baseR + (targetR - baseR) * t;
									grid.radii[r * kCols + c] = (std::max)(grid.radii[r * kCols + c], interpR);
								}
							}
						}
					}
					maxPopRow = neckRow;
				}

				// 3. Two horizontal-only angular smoothing passes (preserves sharp vertical collarbone/neck taper
				//    so bust & wide shoulders NEVER bleed upward into the neck-to-shoulder area!). They only fill
				//    dips: shaving ridges (spine plates, straps) let back hair sink into the armor.
				for (int pass = 0; pass < 2; ++pass) {
					const auto prev = grid.radii;
					for (std::size_t r = minPopRow; r <= maxPopRow; ++r) {
						for (std::size_t c = 0; c < kCols; ++c) {
							const float cur = prev[r * kCols + c];
							if (cur <= 0.5f) {
								continue;
							}
							const float left = prev[r * kCols + ((c + kCols - 1) % kCols)];
							const float right = prev[r * kCols + ((c + 1) % kCols)];
							float       wSum = 0.60f;
							float       valSum = cur * 0.60f;
							if (left > 0.5f) { valSum += left * 0.20f; wSum += 0.20f; }
							if (right > 0.5f) { valSum += right * 0.20f; wSum += 0.20f; }
							const float avg = valSum / wSum;
							grid.radii[r * kCols + c] = (std::max)(cur, avg);
						}
					}
				}

				float maxR = 0.0f;
				for (std::size_t r = minPopRow; r <= maxPopRow; ++r) {
					for (std::size_t c = 0; c < kCols; ++c) {
						maxR = (std::max)(maxR, grid.radii[r * kCols + c]);
					}
				}
				grid.activeZMin = Physics::TorsoSurfaceGrid::kZMin + static_cast<float>(minPopRow) * Physics::TorsoSurfaceGrid::kZStep;
				grid.activeZMax = Physics::TorsoSurfaceGrid::kZMin + static_cast<float>(maxPopRow) * Physics::TorsoSurfaceGrid::kZStep;
				grid.maxRadius = maxR;
				grid.valid = (maxR >= 3.0f);
			}

			profile.valid = grid.valid;
			return profile;
		}
	}

	std::uint64_t ComputeBodyArmorFingerprint(RE::Actor* a_actor)
	{
		if (!a_actor) {
			return 0;
		}
		const auto& biped = a_actor->GetBiped(false);
		if (!biped) {
			return 0;
		}
		std::uint64_t hash = 0xcbf29ce484222325ULL;
		auto          mix = [&](std::uint64_t a_val) {
            hash ^= a_val;
            hash *= 0x100000001b3ULL;
		};
		for (const auto slot : kBodyArmorBipedSlots) {
			const auto& bipObj = biped->objects[slot];
			auto*       clone = bipObj.partClone.get();
			const bool  vis = (clone != nullptr) && !clone->GetAppCulled();
			mix(static_cast<std::uint64_t>(slot));
			mix(reinterpret_cast<std::uintptr_t>(bipObj.item));
			mix(reinterpret_cast<std::uintptr_t>(clone));
			mix(static_cast<std::uint64_t>(vis));
		}
		return hash;
	}

	void SkeletonBoneCache::Refresh(RE::NiAVObject* a_actorRoot)
	{
		bones.fill(nullptr);
		if (!a_actorRoot) {
			return;
		}

		struct BoneLookupSpec
		{
			CollisionBoneId id;
			const char*     exactName;
			const char*     prefixFallback;
		};

		constexpr std::array<BoneLookupSpec, kBoneCount> kSpecs{ {
			{ CollisionBoneId::kHead, "NPC Head [Head]", "NPC Head" },
			{ CollisionBoneId::kNeck, "NPC Neck [Neck]", "NPC Neck" },
			{ CollisionBoneId::kSpine2, "NPC Spine2 [Spn2]", "NPC Spine2" },
			{ CollisionBoneId::kSpine1, "NPC Spine1 [Spn1]", "NPC Spine1" },
			{ CollisionBoneId::kSpine0, "NPC Spine [Spn0]", "NPC Spine " },
			{ CollisionBoneId::kPelvis, "NPC Pelvis [Pelv]", "NPC Pelvis" },
			{ CollisionBoneId::kLClavicle, "NPC L Clavicle [LClv]", "NPC L Clavicle" },
			{ CollisionBoneId::kRClavicle, "NPC R Clavicle [RClv]", "NPC R Clavicle" },
			{ CollisionBoneId::kLUpperArm, "NPC L UpperArm [LUar]", "NPC L UpperArm" },
			{ CollisionBoneId::kRUpperArm, "NPC R UpperArm [RUar]", "NPC R UpperArm" },
			{ CollisionBoneId::kLForearm, "NPC L Forearm [LLar]", "NPC L Forearm" },
			{ CollisionBoneId::kRForearm, "NPC R Forearm [RLar]", "NPC R Forearm" },
			{ CollisionBoneId::kLBreast, "NPC L Breast", "NPC L Breast" },
			{ CollisionBoneId::kRBreast, "NPC R Breast", "NPC R Breast" }
		} };

		for (const auto& spec : kSpecs) {
			RE::NiAVObject* found = a_actorRoot->GetObjectByName(spec.exactName);
			if (!found) {
				RE::BSVisit::TraverseScenegraphObjects(a_actorRoot, [&](RE::NiAVObject* a_obj) {
					if (a_obj && !a_obj->name.empty() && StartsWithCaseInsensitive(a_obj->name.c_str(), spec.prefixFallback)) {
						found = a_obj;
						return RE::BSVisit::BSVisitControl::kStop;
					}
					return RE::BSVisit::BSVisitControl::kContinue;
				});
			}
			if (!found && (spec.id == CollisionBoneId::kLBreast || spec.id == CollisionBoneId::kRBreast)) {
				const char* altPrefix = (spec.id == CollisionBoneId::kLBreast) ? "L Breast" : "R Breast";
				RE::BSVisit::TraverseScenegraphObjects(a_actorRoot, [&](RE::NiAVObject* a_obj) {
					if (a_obj && !a_obj->name.empty() && StartsWithCaseInsensitive(a_obj->name.c_str(), altPrefix)) {
						found = a_obj;
						return RE::BSVisit::BSVisitControl::kStop;
					}
					return RE::BSVisit::BSVisitControl::kContinue;
				});
			}
			bones[static_cast<std::size_t>(spec.id)].reset(found);
		}
	}

	void SkeletonBoneCache::SampleHeadSpacePositions(
		std::array<Math::Vec3, kBoneCount>& a_outPositions,
		std::array<bool, kBoneCount>&       a_outValid) const
	{
		a_outValid.fill(false);
		const auto* headObj = bones[static_cast<std::size_t>(CollisionBoneId::kHead)].get();
		if (!headObj) {
			return;
		}
		const RE::NiTransform invHead = headObj->world.Invert();
		for (std::size_t i = 0; i < kBoneCount; ++i) {
			if (const auto* bone = bones[i].get()) {
				a_outPositions[i] = Math::FromNi(invHead * bone->world.translate);
				a_outValid[i] = true;
			}
		}
	}

	const char* SkipReasonToString(SkipReason a_reason) noexcept
	{
		switch (a_reason) {
		case SkipReason::kNone:
			return "ActiveCandidate";
		case SkipReason::kCollisionProxy:
			return "CollisionProxy";
		case SkipReason::kAlreadySmpExtraData:
			return "AlreadySmpExtraData";
		case SkipReason::kAlreadySmpBones:
			return "AlreadySmpBones";
		case SkipReason::kNonHairName:
			return "NonHairName";
		case SkipReason::kUserExcluded:
			return "UserExcluded";
		case SkipReason::kNoHeadBone:
			return "NoHeadBone";
		case SkipReason::kStaticNonDynamic:
			return "StaticNonDynamic";
		case SkipReason::kTooShortRough:
			return "TooShortRough";
		case SkipReason::kInvalidDynamicData:
			return "InvalidDynamicData";
		default:
			return "Unknown";
		}
	}

	const char* WeightSourceToString(WeightSource a_source) noexcept
	{
		switch (a_source) {
		case WeightSource::kNone:
			return "None";
		case WeightSource::kSkinDataBoneVertData:
			return "NiSkinData";
		case WeightSource::kSkinPartitionWeights:
			return "NiSkinPartition";
		case WeightSource::kRawVertexDataSkinning:
			return "RawVB_VA_SKINNING";
		default:
			return "Unknown";
		}
	}

	const char* CollisionBoneLabel(CollisionBoneId a_id) noexcept
	{
		switch (a_id) {
		case CollisionBoneId::kHead:
			return "Head";
		case CollisionBoneId::kNeck:
			return "Neck";
		case CollisionBoneId::kSpine2:
			return "Spine2";
		case CollisionBoneId::kSpine1:
			return "Spine1";
		case CollisionBoneId::kSpine0:
			return "Spine0";
		case CollisionBoneId::kPelvis:
			return "Pelvis";
		case CollisionBoneId::kLClavicle:
			return "LClavicle";
		case CollisionBoneId::kRClavicle:
			return "RClavicle";
		case CollisionBoneId::kLUpperArm:
			return "LUpperArm";
		case CollisionBoneId::kRUpperArm:
			return "RUpperArm";
		case CollisionBoneId::kLForearm:
			return "LForearm";
		case CollisionBoneId::kRForearm:
			return "RForearm";
		case CollisionBoneId::kLBreast:
			return "LBreast";
		case CollisionBoneId::kRBreast:
			return "RBreast";
		default:
			return "Unknown";
		}
	}

	ActorInspectionResult InspectActor(RE::Actor* a_actor)
	{
		ActorInspectionResult res;
		if (!a_actor) {
			return res;
		}

		res.actorFormID = a_actor->GetFormID();
		res.actorName = SafeStr(a_actor->GetName());
		res.isPlayer = a_actor->IsPlayerRef();
		res.headgearStatus = HeadgearInterop::QueryActorHeadgearStatus(a_actor);
		res.faceNode = a_actor->GetFaceNodeSkinned();

		auto* actorRoot = a_actor->Get3D(false);
		res.bones.Refresh(actorRoot);
		res.headEllipsoid = BuildHeadEllipsoid(a_actor, res.faceNode);
		res.bodySurface = BuildBodySurfaceProfile(a_actor, res.bones, res.headgearStatus, res.faceNode);

		std::vector<RE::BSGeometry*>              discoveredGeoms;
		std::unordered_set<const RE::BSGeometry*> seenGeoms;
		std::unordered_set<std::string>           hairPartNames;
		std::unordered_set<const RE::TESForm*>    wornArmorSet(
            res.headgearStatus.wornHeadArmors.begin(),
            res.headgearStatus.wornHeadArmors.end());

		auto tryAddGeom = [&](RE::BSGeometry* a_geom) {
			if (!a_geom || !seenGeoms.insert(a_geom).second) {
				return;
			}
			if (IsCollisionProxyGeometry(a_geom)) {
				++res.skippedProxyCount;
				return;
			}
			discoveredGeoms.push_back(a_geom);
		};

		const auto& curBiped = a_actor->GetCurrentBiped();
		const auto& thirdBiped = a_actor->GetBiped(false);

		if (!res.headgearStatus.wornWigArmors.empty()) {
			std::unordered_set<const RE::TESForm*> wigSet(
				res.headgearStatus.wornWigArmors.begin(),
				res.headgearStatus.wornWigArmors.end());
			auto scanWig = [&](const RE::BSTSmartPointer<RE::BipedAnim>& a_biped) {
				if (!a_biped) {
					return;
				}
				for (std::uint32_t i = 0; i < RE::BIPED_OBJECTS::kEditorTotal; ++i) {
					const auto& bipObj = a_biped->objects[i];
					if (!bipObj.partClone || !bipObj.item || !wigSet.contains(bipObj.item)) {
						continue;
					}
					RE::BSVisit::TraverseScenegraphGeometries(bipObj.partClone.get(), [&](RE::BSGeometry* a_geom) {
						tryAddGeom(a_geom);
						return RE::BSVisit::BSVisitControl::kContinue;
					});
				}
			};
			scanWig(curBiped);
			if (thirdBiped.get() != curBiped.get()) {
				scanWig(thirdBiped);
			}
		}

		if (discoveredGeoms.empty()) {
			auto addPartAndExtras = [&](RE::BGSHeadPart* a_part) {
				if (!a_part) {
					return;
				}
				if (!a_part->formEditorID.empty()) {
					hairPartNames.emplace(a_part->formEditorID.c_str());
				}
				for (auto* extra : a_part->extraParts) {
					if (extra && !extra->formEditorID.empty()) {
						hairPartNames.emplace(extra->formEditorID.c_str());
					}
				}
			};

			if (auto* npc = a_actor->GetActorBase()) {
				addPartAndExtras(npc->GetCurrentHeadPartByType(RE::BGSHeadPart::HeadPartType::kHair));
				addPartAndExtras(npc->GetHeadPartByType(RE::BGSHeadPart::HeadPartType::kHair));
				if (npc->headParts && npc->numHeadParts > 0) {
					const int count = static_cast<int>(npc->numHeadParts);
					for (int i = 0; i < count; ++i) {
						auto* part = npc->headParts[i];
						if (part && part->type == RE::BGSHeadPart::HeadPartType::kHair) {
							addPartAndExtras(part);
						}
					}
				}
				if (npc->HasOverlays()) {
					auto*               overlays = npc->GetBaseOverlays();
					const std::uint32_t overlayCount = npc->GetNumBaseOverlays();
					if (overlays) {
						for (std::uint32_t i = 0; i < overlayCount; ++i) {
							auto* part = overlays[i];
							if (part && part->type == RE::BGSHeadPart::HeadPartType::kHair) {
								addPartAndExtras(part);
							}
						}
					}
				}
			}

			if (res.faceNode) {
				for (const auto& partName : hairPartNames) {
					if (auto* obj = res.faceNode->GetObjectByName(partName)) {
						if (auto* geom = obj->AsGeometry()) {
							tryAddGeom(geom);
						} else if (auto* node = obj->AsNode()) {
							RE::BSVisit::TraverseScenegraphGeometries(node, [&](RE::BSGeometry* a_geom) {
								tryAddGeom(a_geom);
								return RE::BSVisit::BSVisitControl::kContinue;
							});
						}
					}
				}
				RE::BSVisit::TraverseScenegraphGeometries(res.faceNode, [&](RE::BSGeometry* a_geom) {
					if (!a_geom || seenGeoms.contains(a_geom)) {
						return RE::BSVisit::BSVisitControl::kContinue;
					}
					const std::string gName = SafeStr(a_geom->name.c_str());
					if (HasHairDismemberSlot(a_geom) || hairPartNames.contains(gName)) {
						tryAddGeom(a_geom);
					}
					return RE::BSVisit::BSVisitControl::kContinue;
				});
			}

			auto scanBiped = [&](const RE::BSTSmartPointer<RE::BipedAnim>& a_biped) {
				if (!a_biped) {
					return;
				}
				constexpr std::array<RE::BIPED_OBJECT, 2> kHairBipSlots{
					RE::BIPED_OBJECTS::kHair,
					RE::BIPED_OBJECTS::kLongHair
				};
				for (const auto bipIdx : kHairBipSlots) {
					const auto& bipObj = a_biped->objects[bipIdx];
					if (!bipObj.partClone) {
						continue;
					}
					if (bipObj.item && wornArmorSet.contains(bipObj.item)) {
						continue;
					}
					RE::BSVisit::TraverseScenegraphGeometries(bipObj.partClone.get(), [&](RE::BSGeometry* a_geom) {
						if (!a_geom || seenGeoms.contains(a_geom)) {
							return RE::BSVisit::BSVisitControl::kContinue;
						}
						const std::string gName = SafeStr(a_geom->name.c_str());
						if (HasHairDismemberSlot(a_geom) || !bipObj.item || hairPartNames.contains(gName)) {
							tryAddGeom(a_geom);
						}
						return RE::BSVisit::BSVisitControl::kContinue;
					});
				}
			};
			scanBiped(curBiped);
			if (thirdBiped.get() != curBiped.get()) {
				scanBiped(thirdBiped);
			}
		}

		const float minHang = Settings::GetMinHangLength();

		for (auto* geom : discoveredGeoms) {
			HairShapeReport report;
			report.shapeName = SafeStr(geom->name.c_str());
			report.isLikelyHairlineCompanion = IsLikelyHairlineName(report.shapeName);

			if (IsNonHairPartName(report.shapeName)) {
				report.skipReason = SkipReason::kNonHairName;
				res.allShapeReports.push_back(std::move(report));
				continue;
			}
			if (Settings::MatchesExcludeHairToken(report.shapeName)) {
				report.skipReason = SkipReason::kUserExcluded;
				res.allShapeReports.push_back(std::move(report));
				continue;
			}
			if (HasHdtExtraData(geom, res.faceNode)) {
				report.skipReason = SkipReason::kAlreadySmpExtraData;
				res.allShapeReports.push_back(std::move(report));
				continue;
			}

			const auto& geomData = geom->GetGeometryRuntimeData();
			const auto* skinInst = geomData.skinInstance.get();
			const auto* skinData = skinInst ? skinInst->skinData.get() : nullptr;

			bool hasPhysicsBone = false;
			if (skinInst && skinData && skinInst->bones) {
				const std::uint32_t boneCount = (std::min)(skinData->GetBoneCount(), 1024u);
				report.boneCount = boneCount;
				for (std::uint32_t i = 0; i < boneCount; ++i) {
					const auto* bone = skinInst->bones[i];
					if (!bone) {
						continue;
					}
					const std::string bName = SafeStr(bone->name.c_str());
					if (report.boneNames.size() < 8) {
						report.boneNames.push_back(bName);
					}
					if (bName == "NPC Head [Head]") {
						report.hasHeadBone = true;
						report.skinToHeadBone = skinData->GetBoneDataSkinToBone(i);
					} else {
						report.isMultiBone = true;
						if (report.nonHeadBoneNames.size() < 8) {
							report.nonHeadBoneNames.push_back(bName);
						}
					}
					if (!IsStandardSkeletonBone(bName)) {
						hasPhysicsBone = true;
					}
				}
			}

			if (hasPhysicsBone) {
				report.skipReason = SkipReason::kAlreadySmpBones;
				res.allShapeReports.push_back(std::move(report));
				continue;
			}
			if (!report.hasHeadBone) {
				report.skipReason = SkipReason::kNoHeadBone;
				res.allShapeReports.push_back(std::move(report));
				continue;
			}

			auto* dynShape = geom->AsDynamicTriShape();
			if (!dynShape) {
				if (auto* tri = geom->AsTriShape()) {
					const auto& ts = tri->GetTrishapeRuntimeData();
					report.vertexCount = ts.vertexCount;
					report.triangleCount = ts.triangleCount;
				}
				report.skipReason = SkipReason::kStaticNonDynamic;
				++res.skippedStaticCount;
				res.allShapeReports.push_back(std::move(report));
				continue;
			}

			report.shape = dynShape;
			const auto& tsData = dynShape->GetTrishapeRuntimeData();
			auto&       dynData = dynShape->GetDynamicTrishapeRuntimeData();
			report.vertexCount = tsData.vertexCount;
			report.triangleCount = tsData.triangleCount;

			if (report.vertexCount == 0) {
				report.skipReason = SkipReason::kInvalidDynamicData;
				res.allShapeReports.push_back(std::move(report));
				continue;
			}

			// Probe skin weight summary from NiSkinData
			bool hasSkinDataVerts = false;
			if (skinData && skinInst && skinInst->bones) {
				const std::uint32_t boneCount = (std::min)(skinData->GetBoneCount(), 1024u);
				std::vector<std::uint8_t> influenceCounts(report.vertexCount, 0);
				std::vector<bool>         hasNonHeadWeight(report.vertexCount, false);

				for (std::uint32_t b = 0; b < boneCount; ++b) {
					const auto*         vertData = skinData->GetBoneDataBoneVertData(b);
					const std::uint16_t bVerts = skinData->GetBoneDataVerts(b);
					if (!vertData || bVerts == 0) {
						continue;
					}
					hasSkinDataVerts = true;
					const auto* bone = skinInst->bones[b];
					const bool  isHead = bone && (bone->name == "NPC Head [Head]");
					for (std::uint16_t k = 0; k < bVerts; ++k) {
						const std::uint16_t vIdx = vertData[k].vert;
						if (vIdx < report.vertexCount && vertData[k].weight > 1e-4f) {
							++influenceCounts[vIdx];
							if (!isHead) {
								hasNonHeadWeight[vIdx] = true;
							}
						}
					}
				}
				for (std::uint32_t v = 0; v < report.vertexCount; ++v) {
					if (hasNonHeadWeight[v]) {
						++report.nonHeadWeightedVerts;
					}
					report.maxBoneInfluences = (std::max)(report.maxBoneInfluences, static_cast<std::uint32_t>(influenceCounts[v]));
				}
			}
			if (hasSkinDataVerts) {
				report.weightSource = WeightSource::kSkinDataBoneVertData;
			}

			// Extract real triangle indices across skin partitions and rendererData
			std::unordered_set<const RE::BSGraphics::TriShape*> seenTriShapes;
			auto appendTriShapeIndices = [&](
											 const RE::BSGraphics::TriShape* a_td,
											 const std::uint16_t*            a_triList,
											 const std::uint16_t*            a_vertexMap,
											 std::uint16_t                   a_partVerts,
											 std::uint16_t                   a_partTris) {
				if (!a_td || !seenTriShapes.insert(a_td).second) {
					return;
				}

				const std::uint16_t* idxPtr = nullptr;
				std::uint32_t        triCount = a_partTris;
				bool                 useVertexMap = false;

				if (a_td->rawIndexData) {
					idxPtr = a_td->rawIndexData;
					if (a_td->indexBuffer) {
						REX::W32::D3D11_BUFFER_DESC ibDesc{};
						reinterpret_cast<REX::W32::ID3D11Buffer*>(a_td->indexBuffer)->GetDesc(&ibDesc);
						if (ibDesc.byteWidth >= 6) {
							triCount = ibDesc.byteWidth / (sizeof(std::uint16_t) * 3);
						}
					}
				} else if (a_triList && a_partTris > 0) {
					idxPtr = a_triList;
					if (a_vertexMap && a_partVerts > 0 && report.vertexCount > a_partVerts) {
						bool allInPart = true;
						for (std::uint32_t k = 0; k < static_cast<std::uint32_t>(a_partTris) * 3u; ++k) {
							if (idxPtr[k] >= a_partVerts) {
								allInPart = false;
								break;
							}
						}
						useVertexMap = allInPart;
					}
				}

				if (!idxPtr || triCount == 0) {
					return;
				}

				report.triIndices.reserve(report.triIndices.size() + static_cast<std::size_t>(triCount) * 3u);
				for (std::uint32_t t = 0; t < triCount; ++t) {
					const std::uint16_t r0 = idxPtr[t * 3 + 0];
					const std::uint16_t r1 = idxPtr[t * 3 + 1];
					const std::uint16_t r2 = idxPtr[t * 3 + 2];
					const std::uint32_t i0 = useVertexMap ? a_vertexMap[r0] : r0;
					const std::uint32_t i1 = useVertexMap ? a_vertexMap[r1] : r1;
					const std::uint32_t i2 = useVertexMap ? a_vertexMap[r2] : r2;
					if (i0 >= report.vertexCount || i1 >= report.vertexCount || i2 >= report.vertexCount) {
						continue;
					}
					if (i0 == i1 || i1 == i2 || i0 == i2) {
						continue;
					}
					report.triIndices.push_back(i0);
					report.triIndices.push_back(i1);
					report.triIndices.push_back(i2);
				}
			};

			const auto* skinPart = skinInst ? skinInst->skinPartition.get() : nullptr;
			if (skinPart && skinPart->partitions.data() && skinPart->numPartitions > 0) {
				const auto*         parts = skinPart->partitions.data();
				const std::uint32_t numParts = (std::min)(skinPart->numPartitions, 256u);
				for (std::uint32_t p = 0; p < numParts; ++p) {
					const auto& part = parts[p];
					if (part.triList) {
						report.hasTriList = true;
					}
					if (part.buffData && part.buffData->rawIndexData) {
						report.hasRawIndexData = true;
					}
					if (report.weightSource == WeightSource::kNone) {
						if (part.weights && part.bones) {
							report.weightSource = WeightSource::kSkinPartitionWeights;
						} else if (part.buffData && part.buffData->rawVertexData &&
						           part.buffData->vertexDesc.HasFlag(RE::BSGraphics::Vertex::VF_SKINNED)) {
							report.weightSource = WeightSource::kRawVertexDataSkinning;
						}
					}
					appendTriShapeIndices(part.buffData, part.triList, part.vertexMap, part.vertices, part.triangles);
				}
			}
			if (geomData.rendererData) {
				if (geomData.rendererData->rawIndexData) {
					report.hasRawIndexData = true;
				}
				appendTriShapeIndices(
					geomData.rendererData,
					nullptr,
					nullptr,
					tsData.vertexCount,
					tsData.triangleCount);
			}
			report.triangleCount = static_cast<std::uint32_t>(report.triIndices.size() / 3u);

			// Read rest positions (preferring captured rest pose if MeshUpdater already modified dynamicData)
			bool validDynData = false;
			const void* dynPtr = nullptr;
			{
				RE::BSSpinLockGuard locker(dynData.lock);
				dynPtr = dynData.dynamicData;
			}

			std::vector<Math::Vec3> origPositions;
			if (dynPtr && MeshUpdater::TryGetOriginalPositions(res.actorFormID, dynShape, dynPtr, origPositions) &&
			    origPositions.size() == report.vertexCount) {
				report.headVerts.resize(report.vertexCount);
				for (std::uint32_t v = 0; v < report.vertexCount; ++v) {
					const auto& op = origPositions[v];
					if (op.IsFinite()) {
						const Math::Vec3 pHead = Math::FromNi(report.skinToHeadBone * RE::NiPoint3(op.x, op.y, op.z));
						report.headVerts[v] = pHead;
						report.headSpaceAABB.Expand(pHead);
					}
				}
				validDynData = report.headSpaceAABB.IsValid();
			} else {
				RE::BSSpinLockGuard locker(dynData.lock);
				if (dynData.dynamicData &&
				    dynData.dataSize >= static_cast<std::uint32_t>(report.vertexCount) * 16u) {
					report.headVerts.resize(report.vertexCount);
					const auto* floats = static_cast<const float*>(dynData.dynamicData);
					for (std::uint32_t v = 0; v < report.vertexCount; ++v) {
						const float x = floats[v * 4 + 0];
						const float y = floats[v * 4 + 1];
						const float z = floats[v * 4 + 2];
						if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
							const Math::Vec3 pHead = Math::FromNi(report.skinToHeadBone * RE::NiPoint3(x, y, z));
							report.headVerts[v] = pHead;
							report.headSpaceAABB.Expand(pHead);
						}
					}
					validDynData = report.headSpaceAABB.IsValid();
				}
			}

			if (!validDynData) {
				report.skipReason = SkipReason::kInvalidDynamicData;
				res.allShapeReports.push_back(std::move(report));
				continue;
			}

			report.roughHangDepth = (std::max)(0.0f, 4.0f - report.headSpaceAABB.min.z);
			if (report.roughHangDepth < minHang) {
				report.skipReason = SkipReason::kTooShortRough;
				res.allShapeReports.push_back(std::move(report));
				continue;
			}

			report.skipReason = SkipReason::kNone;
			res.candidateDynamicShapes.push_back(report);
			res.allShapeReports.push_back(std::move(report));
		}

		return res;
	}
}
