#include "DhhCompat.h"
#include "LiveNodeSet.h"
#include "StaticHairBuffers.h"

#include "REX/W32/D3D11.h"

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
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <functional>
#include <mutex>
#include <sstream>
#include <string_view>
#include <unordered_set>

namespace DynamicHairPhysics::DhhCompat
{
	namespace
	{
		using Slot = RE::BGSBipedObjectForm::BipedObjectSlot;
		using SlotMask = REX::TEnumSet<Slot, std::uint32_t>;

		constexpr const char* kDhhIniPath = "Data/SKSE/Plugins/DynamicHelmetHair.ini";
		constexpr const char* kDhhMcmIniPath = "Data/MCM/Settings/DynamicHelmetHair.ini";

		std::atomic<bool>          g_installed{ false };
		std::atomic<std::uint64_t> g_settingsRevision{ 1 };

		std::mutex                      g_settingsMutex;
		Core::DhhSettings               g_baseSettings;  // main INI only (DHH reads it once at startup)
		Core::DhhSettings               g_settings;      // main INI + MCM overrides
		bool                            g_hasMcmTime{ false };
		std::filesystem::file_time_type g_mcmWriteTime{};

		const char* SafeStr(const char* a_str)
		{
			return (a_str && a_str[0] != '\0') ? a_str : "<unnamed>";
		}

		bool ReadWholeFile(const char* a_path, std::string& a_out)
		{
			std::ifstream file(a_path, std::ios::binary);
			if (!file) {
				return false;
			}
			std::ostringstream ss;
			ss << file.rdbuf();
			a_out = ss.str();
			return true;
		}

		bool TryGetWriteTime(const char* a_path, std::filesystem::file_time_type& a_out)
		{
			std::error_code ec;
			const auto      t = std::filesystem::last_write_time(a_path, ec);
			if (ec) {
				return false;
			}
			a_out = t;
			return true;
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

		bool MatchesForceHide(const Core::DhhSettings& a_s, std::string_view a_name, std::string_view a_edid)
		{
			return Core::ContainsToken(a_name, a_s.forceHideTokens) || Core::ContainsToken(a_edid, a_s.forceHideTokens);
		}

		bool MatchesForceShow(const Core::DhhSettings& a_s, std::string_view a_name, std::string_view a_edid)
		{
			return Core::ContainsToken(a_name, a_s.forceShowTokens) || Core::ContainsToken(a_edid, a_s.forceShowTokens);
		}

		// DHH IsWigArmor
		bool IsWigArmorImpl(const Core::DhhSettings& a_s, const RE::TESObjectARMO* a_armor, RE::TESRace* a_race)
		{
			if (!a_armor) {
				return false;
			}
			const char*            rawName = a_armor->GetName();
			const std::string_view name = rawName ? rawName : "";
			const std::string_view edid = GetArmorEditorID(a_armor);

			if (MatchesForceHide(a_s, name, edid) || MatchesForceShow(a_s, name, edid)) {
				return false;
			}

			const std::uint32_t numKw = a_armor->GetNumKeywords();
			for (std::uint32_t i = 0; i < numKw; ++i) {
				const auto kw = a_armor->GetKeywordAt(i);
				if (kw && *kw && !(*kw)->formEditorID.empty()) {
					if (Core::MatchesWigText((*kw)->formEditorID.c_str(), a_s)) {
						return true;
					}
				}
			}

			if (Core::MatchesWigText(name, a_s) || Core::MatchesWigText(edid, a_s)) {
				return true;
			}

			for (const auto* arma : a_armor->armorAddons) {
				if (!arma || (a_race && !arma->IsValidRace(a_race))) {
					continue;
				}
				const char* mPath = arma->bipedModels[RE::SEXES::kMale].GetModel();
				const char* fPath = arma->bipedModels[RE::SEXES::kFemale].GetModel();
				if ((mPath && Core::MatchesWigText(mPath, a_s)) || (fPath && Core::MatchesWigText(fPath, a_s))) {
					return true;
				}
			}
			return false;
		}

		struct ArmorClassification
		{
			bool isWig{ false };
			bool hasHeadSlot{ false };
			bool hasBodySlot{ false };
			bool hasHairOrLongHair{ false };
			bool isForceShow{ false };
			bool isPreHood{ false };
			bool isExcludedHeadgear{ false };
			bool isActiveHeadgear{ false };
		};

		// DHH ClassifyArmorHeadSlots
		ArmorClassification ClassifyArmor(const Core::DhhSettings& a_s, const RE::TESObjectARMO* a_armor, RE::TESRace* a_race)
		{
			ArmorClassification info;
			if (!a_armor) {
				return info;
			}

			SlotMask                               combinedMask = a_armor->GetSlotMask();
			std::vector<const RE::TESObjectARMA*> matchingAddons;
			for (const auto* arma : a_armor->armorAddons) {
				if (arma && (!a_race || arma->IsValidRace(a_race))) {
					matchingAddons.push_back(arma);
					combinedMask.set(arma->GetSlotMask().get());
				}
			}

			info.hasHeadSlot = combinedMask.any(Slot::kHead);
			info.hasBodySlot = combinedMask.any(Slot::kBody);
			info.hasHairOrLongHair = combinedMask.any(Slot::kHair) || combinedMask.any(Slot::kLongHair);
			info.isWig = IsWigArmorImpl(a_s, a_armor, a_race);
			if (info.isWig) {
				return info;
			}

			const char*            rawName = a_armor->GetName();
			const std::string_view name = rawName ? rawName : "";
			const std::string_view edid = GetArmorEditorID(a_armor);

			const bool isForceHide = MatchesForceHide(a_s, name, edid);
			const bool isForceShow = !isForceHide && MatchesForceShow(a_s, name, edid);
			const bool isHiddenBySlotOrForce = info.hasHeadSlot || isForceHide;

			bool isPreHood = false;
			if (!isHiddenBySlotOrForce && !isForceShow && info.hasHairOrLongHair) {
				if (info.hasBodySlot) {
					isPreHood = true;
				} else if (!Core::HasHelmetOverrideKeyword(name)) {
					if (Core::HasHoodKeyword(name) || Core::HasHoodKeyword(edid)) {
						isPreHood = true;
					} else {
						for (const auto* arma : matchingAddons) {
							const char* mPath = arma->bipedModels[RE::SEXES::kMale].GetModel();
							const char* fPath = arma->bipedModels[RE::SEXES::kFemale].GetModel();
							if ((mPath && Core::HasHoodKeyword(mPath)) || (fPath && Core::HasHoodKeyword(fPath))) {
								isPreHood = true;
								break;
							}
						}
					}
				}
			}

			info.isForceShow = isForceShow;
			info.isPreHood = isPreHood;
			info.isExcludedHeadgear = isHiddenBySlotOrForce || (isPreHood && a_s.hoodHairMode == 0);
			info.isActiveHeadgear = !info.isExcludedHeadgear && info.hasHairOrLongHair;
			return info;
		}

		// DHH HeadgearAppearanceReplaced (transmog guard)
		bool HeadgearAppearanceReplaced(RE::Actor* a_actor, const RE::TESObjectARMO* a_armor)
		{
			if (!a_actor || !a_armor) {
				return false;
			}
			const auto& biped = a_actor->GetBiped(false);
			if (!biped) {
				return false;
			}
			for (const auto& object : biped->objects) {
				if (object.item == a_armor && object.partClone && object.addon) {
					const bool owned = std::find(a_armor->armorAddons.begin(), a_armor->armorAddons.end(), object.addon) !=
					                   a_armor->armorAddons.end();
					if (!owned) {
						return true;
					}
				}
			}
			return false;
		}

		// The mesh a piece of headgear draws, as DHH 1.4.0 tells it (ComputeHeadgear3DFingerprint, meshHash): Weapon and
		// Armor Destruction dents and breaks a worn helmet by giving the same geometry another skin partition.
		void MixHeadgearMesh(RE::NiAVObject* a_clone, const std::function<void(std::uint64_t)>& a_mix)
		{
			RE::BSVisit::TraverseScenegraphGeometries(a_clone, [&](RE::BSGeometry* a_geom) {
				const auto* skinInst = a_geom ? a_geom->GetGeometryRuntimeData().skinInstance.get() : nullptr;
				const auto* skinPart = skinInst ? skinInst->skinPartition.get() : nullptr;
				const auto* parts = skinPart ? skinPart->partitions.data() : nullptr;
				if (!parts) {
					return RE::BSVisit::BSVisitControl::kContinue;
				}
				a_mix(reinterpret_cast<std::uintptr_t>(skinPart));
				a_mix(skinPart->vertexCount);
				const std::uint32_t numParts = (std::min)(skinPart->numPartitions, 256u);
				if (auto* td = numParts > 0 ? parts[0].buffData : nullptr; td && td->rawVertexData && skinPart->vertexCount > 0) {
					auto                vertexDesc = td->vertexDesc;
					const std::uint32_t stride = vertexDesc.GetSize();
					const std::uint32_t lastVertex = skinPart->vertexCount - 1;
					if (std::array<std::uint32_t, 3> position{}; stride >= sizeof(position)) {
						for (const std::uint32_t v : { 0u, lastVertex / 2, lastVertex }) {
							std::memcpy(position.data(), td->rawVertexData + static_cast<std::size_t>(v) * stride, sizeof(position));
							for (const auto word : position) {
								a_mix(word);
							}
						}
					}
				}
				for (std::uint32_t p = 0; p < numParts; ++p) {
					a_mix(parts[p].triangles);
				}
				return RE::BSVisit::BSVisitControl::kContinue;
			});
		}

		// DHH ComputeHeadgear3DFingerprint. a_withMesh: DHH 1.4.0 and later also fit again when the mesh changes.
		std::uint64_t ComputeHeadgear3DFingerprint(RE::Actor* a_actor, const RE::TESObjectARMO* a_headgear, bool a_withMesh)
		{
			std::uint64_t hash = 0xcbf29ce484222325ULL;
			if (!a_actor || !a_headgear) {
				return hash;
			}
			const auto& biped = a_actor->GetBiped(false);
			if (!biped) {
				return hash;
			}
			auto mix = [&](std::uint64_t a_val) {
				hash ^= a_val;
				hash *= 0x100000001b3ULL;
			};
			const RE::NiAVObject* lastClone = nullptr;  // headgear in several slots can share one clone
			for (std::uint32_t i = 0; i < RE::BIPED_OBJECTS::kEditorTotal; ++i) {
				const auto& bipObj = biped->objects[i];
				if (bipObj.item != a_headgear) {
					continue;
				}
				auto*      clone = bipObj.partClone.get();
				const bool visible = (clone != nullptr) && !clone->GetAppCulled();
				mix(i);
				mix(reinterpret_cast<std::uintptr_t>(bipObj.addon));
				mix(reinterpret_cast<std::uintptr_t>(clone));
				mix(static_cast<std::uint64_t>(visible));
				if (a_withMesh && visible && clone != lastClone) {  // hidden headgear keeps its fit until it shows again
					lastClone = clone;
					MixHeadgearMesh(clone, mix);
				}
			}
			return hash;
		}

		// DHH IsEligibleNPC, with DHH's own settings
		bool IsDhhEligibleNPC(const Core::DhhSettings& a_s, RE::Actor* a_actor)
		{
			if (!a_s.enableNPCs || !a_actor || a_actor->IsPlayerRef()) {
				return false;
			}
			if (a_actor->IsDisabled() || a_actor->IsDeleted() || a_actor->IsDead()) {
				return false;
			}
			if (a_s.followersOnly && !a_actor->IsPlayerTeammate()) {
				return false;
			}
			if (!a_actor->Get3D(false) || !a_actor->GetFaceNodeSkinned() || !a_actor->GetActorBase()) {
				return false;
			}
			auto* race = a_actor->GetRace();
			if (!race || !race->data.flags.any(RE::RACE_DATA::Flag::kFaceGenHead)) {
				return false;
			}
			if (auto* player = RE::PlayerCharacter::GetSingleton()) {
				if ((a_actor->GetPosition() - player->GetPosition()).SqrLength() > a_s.maxNPCDistance * a_s.maxNPCDistance) {
					return false;
				}
			}
			return true;
		}

		// -----------------------------------------------------------------------------------------
		// Geometry (DHH HairSolver helpers)
		// -----------------------------------------------------------------------------------------
		using StaticHair::HalfToFloat;

		bool FindHeadBoneSkinToBone(RE::BSGeometry* a_geom, const LiveNodeSet& a_liveNodes, RE::NiTransform& a_outSkinToBone)
		{
			if (!a_geom) {
				return false;
			}
			const auto* skinInst = a_geom->GetGeometryRuntimeData().skinInstance.get();
			const auto* skinData = skinInst ? skinInst->skinData.get() : nullptr;
			if (!skinInst || !skinData || !skinInst->bones) {
				return false;
			}
			const std::uint32_t boneCount = skinData->GetBoneCount();
			if (boneCount == 0 || boneCount >= 1024) {
				return false;
			}
			for (std::uint32_t i = 0; i < boneCount; ++i) {
				const auto* bone = skinInst->bones[i];
				if (a_liveNodes.Contains(bone) && bone->name == "NPC Head [Head]") {
					a_outSkinToBone = skinData->GetBoneDataSkinToBone(i);
					return true;
				}
			}
			return false;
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

		std::vector<std::uint16_t> BuildGlobalPartitionIndices(
			const std::uint16_t* a_rawIndexData,
			const std::uint16_t* a_triList,
			const std::uint16_t* a_vertexMap,
			std::uint32_t        a_partVerts,
			std::uint32_t        a_idxCount,
			std::uint32_t        a_vertCount)
		{
			std::vector<std::uint16_t> out;
			if (a_idxCount == 0) {
				return out;
			}
			if (a_rawIndexData) {
				out.assign(a_rawIndexData, a_rawIndexData + a_idxCount);
				return out;
			}
			if (!a_triList || a_vertCount == 0) {
				return out;
			}
			bool isLocal = a_vertexMap != nullptr && a_partVerts > 0;
			if (isLocal) {
				for (std::uint32_t k = 0; k < a_idxCount; ++k) {
					if (a_triList[k] >= a_partVerts) {
						isLocal = false;
						break;
					}
				}
			}
			out.resize(a_idxCount);
			for (std::uint32_t k = 0; k < a_idxCount; ++k) {
				const std::uint16_t idx = isLocal ? a_vertexMap[a_triList[k]] : a_triList[k];
				if (idx >= a_vertCount) {
					out.clear();
					return out;
				}
				out[k] = idx;
			}
			return out;
		}

		Math::Vec3 ToVec3(const RE::NiPoint3& a_p) noexcept
		{
			return { a_p.x, a_p.y, a_p.z };
		}

		// DHH ExtractShapeTriangles: bind-pose helmet triangles moved into head-bone space.
		void ExtractShapeTriangles(
			RE::BSGeometry*                                      a_geom,
			const RE::NiTransform&                               a_skinToHeadBone,
			bool                                                 a_filterBodySlotTriangles,
			std::unordered_set<const RE::BSGraphics::TriShape*>& a_seenTriShapes,
			std::vector<Core::Triangle>&                         a_outTris,
			Core::Aabb&                                          a_outAabb)
		{
			const auto* skinInst = a_geom->GetGeometryRuntimeData().skinInstance.get();
			const auto* skinPart = skinInst ? skinInst->skinPartition.get() : nullptr;
			if (!skinPart || !skinPart->partitions.data() || skinPart->numPartitions == 0) {
				return;
			}

			const auto*         parts = skinPart->partitions.data();
			const std::uint32_t numParts = (std::min)(skinPart->numPartitions, 256u);

			for (std::uint32_t p = 0; p < numParts; ++p) {
				const auto& part = parts[p];
				auto*       td = part.buffData;
				if (!td || !a_seenTriShapes.insert(td).second || !td->rawVertexData) {
					continue;
				}

				auto          vdesc = td->vertexDesc;
				std::uint32_t actualStride = vdesc.GetSize();
				std::uint32_t vbBytes = 0;
				if (td->vertexBuffer) {
					REX::W32::D3D11_BUFFER_DESC vbDesc{};
					td->vertexBuffer->GetDesc(&vbDesc);
					vbBytes = vbDesc.byteWidth;
				}

				std::uint32_t vertCount = skinPart->vertexCount > 0 ? skinPart->vertexCount : static_cast<std::uint32_t>(part.vertices);
				if (vertCount == 0 && actualStride > 0 && vbBytes > 0) {
					vertCount = vbBytes / actualStride;
				}
				if (vertCount > 0 && vbBytes > 0 && (vbBytes % vertCount) == 0) {
					actualStride = vbBytes / vertCount;
				}
				if (vertCount == 0 || actualStride < 6) {
					continue;
				}

				const std::uint32_t posOff = vdesc.GetAttributeOffset(RE::BSGraphics::Vertex::VA_POSITION);
				const std::uint32_t posByteWidth = ComputePositionByteWidth(vdesc, actualStride);
				const bool          isFloatPos =
					vdesc.HasFlag(RE::BSGraphics::Vertex::VF_FULLPREC) ||
					vdesc.HasFlag(RE::BSGraphics::Vertex::VF_SKINNED) ||
					posByteWidth >= 12;
				if ((isFloatPos && posOff + 12 > actualStride) || (!isFloatPos && posOff + 6 > actualStride)) {
					continue;
				}

				std::uint32_t triCount = part.triangles;
				if (td->rawIndexData && td->indexBuffer) {
					REX::W32::D3D11_BUFFER_DESC ibDesc{};
					td->indexBuffer->GetDesc(&ibDesc);
					if (ibDesc.byteWidth >= 6) {
						triCount = ibDesc.byteWidth / (sizeof(std::uint16_t) * 3);
					}
				}

				const std::vector<std::uint16_t> partIndices = BuildGlobalPartitionIndices(
					td->rawIndexData,
					part.triList,
					part.vertexMap,
					part.vertices,
					triCount * 3u,
					vertCount);
				if (triCount == 0 || partIndices.size() != static_cast<std::size_t>(triCount) * 3u) {
					continue;
				}

				std::vector<Math::Vec3> headVerts(vertCount);
				std::vector<bool>       validVert(vertCount, false);
				const auto*             vtxBase = td->rawVertexData;
				for (std::uint32_t v = 0; v < vertCount; ++v) {
					const auto* vp = vtxBase + static_cast<std::size_t>(v) * actualStride + posOff;
					float       x = 0.0f, y = 0.0f, z = 0.0f;
					if (isFloatPos) {
						std::memcpy(&x, vp + 0, sizeof(float));
						std::memcpy(&y, vp + 4, sizeof(float));
						std::memcpy(&z, vp + 8, sizeof(float));
					} else {
						std::uint16_t hx = 0, hy = 0, hz = 0;
						std::memcpy(&hx, vp + 0, sizeof(std::uint16_t));
						std::memcpy(&hy, vp + 2, sizeof(std::uint16_t));
						std::memcpy(&hz, vp + 4, sizeof(std::uint16_t));
						x = HalfToFloat(hx);
						y = HalfToFloat(hy);
						z = HalfToFloat(hz);
					}
					if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
						headVerts[v] = ToVec3(a_skinToHeadBone * RE::NiPoint3(x, y, z));
						validVert[v] = true;
					}
				}

				const std::uint16_t* idxPtr = partIndices.data();
				for (std::uint32_t t = 0; t < triCount; ++t) {
					const std::uint16_t i0 = idxPtr[t * 3 + 0];
					const std::uint16_t i1 = idxPtr[t * 3 + 1];
					const std::uint16_t i2 = idxPtr[t * 3 + 2];
					if (i0 >= vertCount || i1 >= vertCount || i2 >= vertCount) {
						continue;
					}
					if (!validVert[i0] || !validVert[i1] || !validVert[i2]) {
						continue;
					}
					const auto& p0 = headVerts[i0];
					const auto& p1 = headVerts[i1];
					const auto& p2 = headVerts[i2];
					if (a_filterBodySlotTriangles && p0.z < -24.0f && p1.z < -24.0f && p2.z < -24.0f) {
						continue;
					}
					Core::Triangle tri;
					if (!Core::MakeTriangle(p0, p1, p2, tri)) {
						continue;
					}
					a_outAabb.Expand(tri.bounds);
					a_outTris.push_back(tri);
				}
			}
		}

		// DHH ExtractHelmetTrianglesInHeadSpace. Like DHH 1.4.0 it leaves out see-through effect layers, such as the shadow
		// behind the eye holes of the male Iron Helmet: they do not hold hair in. Headgear made of nothing else is used.
		std::vector<Core::Triangle> ExtractHelmetTriangles(
			RE::Actor*               a_actor,
			const RE::TESObjectARMO* a_headgear,
			bool                     a_filterBodySlotTriangles,
			const LiveNodeSet&       a_liveNodes,
			Core::Aabb&              a_outAabb)
		{
			std::vector<Core::Triangle> tris;
			std::vector<Core::Triangle> effectTris;
			Core::Aabb                  effectAabb;
			const bool                  splitEffects = GetSettings().watchesFixedVertices;
			if (!a_actor || !a_headgear) {
				return tris;
			}
			const auto& biped = a_actor->GetBiped(false);
			if (!biped) {
				return tris;
			}

			std::unordered_set<const RE::NiAVObject*>           seenClones;
			std::unordered_set<const RE::BSGraphics::TriShape*> seenTriShapes;
			for (std::uint32_t i = 0; i < RE::BIPED_OBJECTS::kEditorTotal; ++i) {
				const auto& bipObj = biped->objects[i];
				if (bipObj.item != a_headgear || !bipObj.partClone) {
					continue;
				}
				auto* clone = bipObj.partClone.get();
				if (!seenClones.insert(clone).second) {
					continue;
				}
				RE::BSVisit::TraverseScenegraphGeometries(clone, [&](RE::BSGeometry* a_geom) {
					if (!a_geom || a_geom->GetAppCulled()) {
						return RE::BSVisit::BSVisitControl::kContinue;
					}
					RE::NiTransform skinToHeadBone;
					if (!FindHeadBoneSkinToBone(a_geom, a_liveNodes, skinToHeadBone)) {
						return RE::BSVisit::BSVisitControl::kContinue;
					}
					const bool isEffect = splitEffects &&
					                      netimmerse_cast<RE::BSEffectShaderProperty*>(a_geom->GetGeometryRuntimeData().shaderProperty.get()) != nullptr;
					ExtractShapeTriangles(
						a_geom,
						skinToHeadBone,
						a_filterBodySlotTriangles,
						seenTriShapes,
						isEffect ? effectTris : tris,
						isEffect ? effectAabb : a_outAabb);
					return RE::BSVisit::BSVisitControl::kContinue;
				});
			}
			if (tris.empty() && !effectTris.empty()) {
				a_outAabb = effectAabb;
				return effectTris;
			}
			return tris;
		}

		// DHH BuildHeadContextInHeadSpace (origin part): skull origin from the face mesh bounds.
		bool ComputeSkullOrigin(
			RE::Actor*           a_actor,
			RE::BSFaceGenNiNode* a_faceNode,
			const LiveNodeSet&   a_liveNodes,
			Math::Vec3&          a_outOrigin)
		{
			if (!a_actor || !a_faceNode) {
				return false;
			}
			RE::BSDynamicTriShape* headShape = nullptr;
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
						if (Core::ContainsCaseInsensitive(SafeStr(dyn->name.c_str()), "Head")) {
							headShape = dyn;
							break;
						}
					}
				}
			}
			if (!headShape) {
				return false;
			}

			RE::NiTransform skinToHeadBone;
			if (!FindHeadBoneSkinToBone(headShape, a_liveNodes, skinToHeadBone)) {
				return false;
			}
			const auto vertCount = headShape->GetTrishapeRuntimeData().vertexCount;
			auto&      dynData = headShape->GetDynamicTrishapeRuntimeData();
			Core::Aabb headAabb;
			{
				RE::BSSpinLockGuard locker(dynData.lock);
				if (dynData.dynamicData && vertCount > 0 &&
				    dynData.dataSize >= static_cast<std::uint32_t>(vertCount) * 16u) {
					const auto* floats = static_cast<const float*>(dynData.dynamicData);
					for (std::uint32_t i = 0; i < vertCount; ++i) {
						const float x = floats[i * 4 + 0];
						const float y = floats[i * 4 + 1];
						const float z = floats[i * 4 + 2];
						if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
							headAabb.Expand(ToVec3(skinToHeadBone * RE::NiPoint3(x, y, z)));
						}
					}
				}
			}
			if (!headAabb.IsValid()) {
				return false;
			}
			a_outOrigin = Core::SkullOriginFromHeadAabb(headAabb);
			return true;
		}
	}

	const char* StateToString(DhhState a_state) noexcept
	{
		switch (a_state) {
		case DhhState::kNotHandled:
			return "NotHandled";
		case DhhState::kNoHeadgear:
			return "NoHeadgear";
		case DhhState::kHidden:
			return "Hidden";
		case DhhState::kFitted:
			return "Fitted";
		case DhhState::kSuspended:
			return "Suspended";
		default:
			return "Unknown";
		}
	}

	void Initialize()
	{
		const bool present =
			(::GetModuleHandleW(L"DynamicHelmetHair.dll") != nullptr) ||
			(::GetModuleHandleW(L"DynamicHelmetHair") != nullptr);
		g_installed.store(present, std::memory_order_release);
		if (!present) {
			return;
		}

		Core::DhhSettings base;
		// This export came with 1.4.0, together with the closer watch on the hair (HairBaseTracking.h).
		const HMODULE dhh = ::GetModuleHandleW(L"DynamicHelmetHair.dll");
		base.watchesFixedVertices = dhh && ::GetProcAddress(dhh, "DHH_IsHandlingActor") != nullptr;
		std::string text;
		const bool  hasMain = ReadWholeFile(kDhhIniPath, text);
		if (hasMain) {
			Core::ParseDhhIni(text, base);
		}

		Core::DhhSettings merged = base;
		bool              hasMcm = false;
		std::filesystem::file_time_type mcmTime{};
		if (ReadWholeFile(kDhhMcmIniPath, text)) {
			Core::ParseDhhMcmIni(text, merged);
			hasMcm = TryGetWriteTime(kDhhMcmIniPath, mcmTime);
		}

		{
			std::scoped_lock lock(g_settingsMutex);
			g_baseSettings = base;
			g_settings = merged;
			g_hasMcmTime = hasMcm;
			g_mcmWriteTime = mcmTime;
		}
		g_settingsRevision.fetch_add(1, std::memory_order_acq_rel);

		logs::info(
			"[DhhCompat] Dynamic Helmet Hair detected; companion mode mirrors its settings (ini={}, bEnabled={}, fPushMargin={:.2f}, fRimFeatherHeight={:.2f}, iHoodHairMode={}, fHoodDrapeThresholdZ={:.1f}, forceHide={}, forceShow={}, wigTokens={}, closeWatch={})",
			hasMain ? "found" : "defaults",
			merged.enabled,
			merged.pushMargin,
			merged.rimFeatherHeight,
			merged.hoodHairMode,
			merged.hoodDrapeThresholdZ,
			merged.forceHideTokens.size(),
			merged.forceShowTokens.size(),
			merged.wigKeywordTokens.size(),
			merged.watchesFixedVertices);
	}

	bool IsInstalled() noexcept
	{
		return g_installed.load(std::memory_order_acquire);
	}

	bool ReloadMcmIfChanged()
	{
		if (!IsInstalled()) {
			return false;
		}
		std::filesystem::file_time_type t{};
		const bool                      hasTime = TryGetWriteTime(kDhhMcmIniPath, t);
		{
			std::scoped_lock lock(g_settingsMutex);
			if (hasTime == g_hasMcmTime && (!hasTime || t == g_mcmWriteTime)) {
				return false;
			}
		}

		std::string text;
		const bool  readOk = hasTime && ReadWholeFile(kDhhMcmIniPath, text);

		bool changed = false;
		bool enabled = false;
		{
			std::scoped_lock lock(g_settingsMutex);
			g_hasMcmTime = hasTime;
			g_mcmWriteTime = t;
			if (!readOk) {
				return false;  // DHH keeps its current values when the MCM file is missing
			}
			Core::DhhSettings merged = g_settings;
			Core::ParseDhhMcmIni(text, merged);
			changed = merged.enabled != g_settings.enabled ||
			          merged.enableNPCs != g_settings.enableNPCs ||
			          merged.followersOnly != g_settings.followersOnly;
			g_settings = merged;
			enabled = merged.enabled;
		}
		if (changed) {
			g_settingsRevision.fetch_add(1, std::memory_order_acq_rel);
			logs::info("[DhhCompat] Dynamic Helmet Hair MCM settings changed (bEnabled={})", enabled);
		}
		return changed;
	}

	Core::DhhSettings GetSettings()
	{
		std::scoped_lock lock(g_settingsMutex);
		return g_settings;
	}

	std::uint64_t GetSettingsRevision() noexcept
	{
		return g_settingsRevision.load(std::memory_order_acquire);
	}

	bool IsWigArmor(const RE::TESObjectARMO* a_armor, RE::TESRace* a_race)
	{
		const auto s = GetSettings();
		return IsWigArmorImpl(s, a_armor, a_race);
	}

	bool IsHeadgearRelevantForm(const RE::TESForm* a_form, RE::TESRace* a_race)
	{
		const auto* armo = a_form ? a_form->As<RE::TESObjectARMO>() : nullptr;
		if (!armo) {
			return false;
		}
		constexpr auto kHeadBits =
			static_cast<std::uint32_t>(Slot::kHead) |
			static_cast<std::uint32_t>(Slot::kHair) |
			static_cast<std::uint32_t>(Slot::kLongHair) |
			static_cast<std::uint32_t>(Slot::kCirclet);
		SlotMask mask = armo->GetSlotMask();
		for (const auto* arma : armo->armorAddons) {
			if (arma && (!a_race || arma->IsValidRace(a_race))) {
				mask.set(arma->GetSlotMask().get());
			}
		}
		if ((mask.underlying() & kHeadBits) != 0) {
			return true;
		}
		return IsWigArmor(armo, a_race);
	}

	DhhView EvaluateActor(RE::Actor* a_actor)
	{
		DhhView view;
		if (!a_actor || !IsInstalled()) {
			return view;
		}

		const auto s = GetSettings();
		if (!s.enabled) {
			return view;
		}
		if (!a_actor->IsPlayerRef() && !IsDhhEligibleNPC(s, a_actor)) {
			return view;
		}

		// DHH FindCurrentHeadgearState
		auto*                                        race = a_actor->GetRace();
		std::unordered_set<const RE::TESObjectARMO*> seen;
		constexpr std::array<Slot, 4>                kHeadSlots{ Slot::kHead, Slot::kHair, Slot::kLongHair, Slot::kCirclet };
		for (const auto slot : kHeadSlots) {
			auto* worn = a_actor->GetWornArmor(slot);
			if (!worn || !seen.insert(worn).second) {
				continue;
			}
			const auto cls = ClassifyArmor(s, worn, race);
			if (cls.isWig) {
				view.wornWigArmors.push_back(worn);
				continue;
			}
			view.wornHeadArmors.push_back(worn);
			view.hasHeadSlot30 = view.hasHeadSlot30 || cls.hasHeadSlot;
			view.hasHairOrLongHairSlot = view.hasHairOrLongHairSlot || cls.hasHairOrLongHair;
			if (cls.isExcludedHeadgear) {
				view.hasHiddenHairHeadgear = true;
			} else if (cls.isActiveHeadgear && !view.activeHeadgear) {
				view.activeHeadgear = worn;
				view.isPreHood = cls.isPreHood;
				view.isForceOpen = cls.isForceShow;
				view.hasBodySlot = cls.hasBodySlot;
			}
		}
		if (const auto& biped = a_actor->GetBiped(false)) {
			for (std::uint32_t i = 0; i < RE::BIPED_OBJECTS::kEditorTotal; ++i) {
				auto* item = biped->objects[i].item;
				auto* armo = item ? item->As<RE::TESObjectARMO>() : nullptr;
				if (!armo || seen.contains(armo)) {
					continue;
				}
				if (IsWigArmorImpl(s, armo, race)) {
					seen.insert(armo);
					view.wornWigArmors.push_back(armo);
				}
			}
		}

		// DHH UpdateActorHeadgear decision order
		if (view.activeHeadgear && HeadgearAppearanceReplaced(a_actor, view.activeHeadgear)) {
			view.state = DhhState::kSuspended;
		} else if (!view.hasHiddenHairHeadgear && view.activeHeadgear) {
			view.state = DhhState::kFitted;
		} else if (view.hasHiddenHairHeadgear) {
			view.state = DhhState::kHidden;
		} else {
			view.state = DhhState::kNoHeadgear;
		}

		if (view.activeHeadgear) {
			view.headgear3DFingerprint = ComputeHeadgear3DFingerprint(a_actor, view.activeHeadgear, GetSettings().watchesFixedVertices);
		}

		std::uint64_t hash = 0xcbf29ce484222325ULL;
		auto          mix = [&](std::uint64_t a_val) {
            hash ^= a_val;
            hash *= 0x100000001b3ULL;
		};
		mix(static_cast<std::uint64_t>(view.state));
		mix(view.activeHeadgear ? view.activeHeadgear->GetFormID() : 0u);
		mix((view.isPreHood ? 1u : 0u) | (view.isForceOpen ? 2u : 0u) | (view.hasBodySlot ? 4u : 0u) |
		    (view.hasHiddenHairHeadgear ? 8u : 0u));
		mix(view.headgear3DFingerprint);
		for (const auto* wig : view.wornWigArmors) {
			mix(wig ? wig->GetFormID() : 0u);
		}
		mix(GetSettingsRevision());
		view.signature = hash;
		return view;
	}

	FitContext BuildFitContext(RE::Actor* a_actor, RE::BSFaceGenNiNode* a_faceNode, const DhhView& a_view)
	{
		FitContext ctx;
		if (!a_actor || a_view.state != DhhState::kFitted || !a_view.activeHeadgear) {
			return ctx;
		}
		const auto s = GetSettings();

		const LiveNodeSet liveNodes(a_actor);
		Core::Aabb        helmetAabb;
		auto              tris = ExtractHelmetTriangles(a_actor, a_view.activeHeadgear, a_view.hasBodySlot, liveNodes, helmetAabb);
		if (tris.empty()) {
			return ctx;  // DHH: kNoHelmetGeometry -> retries, then restores the hair
		}

		const bool drapeHood = !a_view.isForceOpen && (helmetAabb.min.z < s.hoodDrapeThresholdZ);
		const bool detectedAsHood = !a_view.isForceOpen && (a_view.isPreHood || drapeHood);
		if (detectedAsHood && s.hoodHairMode == 0) {
			ctx.degradedToHidden = true;
			return ctx;
		}

		ctx.hasGeometry = true;
		ctx.hoodMode = detectedAsHood && (s.hoodHairMode == 1);
		ctx.triangleCount = tris.size();
		ctx.helmetAabb = helmetAabb;
		ctx.helmet.Build(std::move(tris));

		Math::Vec3 origin{};
		if (ComputeSkullOrigin(a_actor, a_faceNode, liveNodes, origin)) {
			ctx.origin = origin;
			ctx.originFromHead = true;
		} else {
			ctx.origin = helmetAabb.Centroid();
		}

		if (!ctx.hoodMode) {
			if (s.rimFeatherHeight > 0.0f || s.rimSlopeFactor > 0.0f) {
				ctx.rim = Core::BuildRimProfile(ctx.helmet, ctx.origin, ctx.helmetAabb);
			}
			ctx.cutouts = Core::BuildCutoutGrid(ctx.helmet, ctx.origin, ctx.helmetAabb);
		}
		return ctx;
	}
}
