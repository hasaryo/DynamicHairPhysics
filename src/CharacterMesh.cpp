#include "CharacterMesh.h"

#include "StaticHairBuffers.h"

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstring>

namespace DynamicHairPhysics::TressFx
{
	using Strands::ColliderMesh;
	using Strands::Mat4;
	using Strands::Pose;
	using Strands::Quat;
	using Strands::Vec2;
	using Strands::Vec3;

	Mat4 ToMatrix(const RE::NiTransform& a_transform, const RE::NiPoint3& a_anchor)
	{
		Mat4 out;
		for (int r = 0; r < 3; ++r) {
			for (int c = 0; c < 3; ++c) {
				out.m[r][c] = a_transform.rotate.entry[c][r] * a_transform.scale;
			}
		}
		const auto at = Relative(a_transform.translate, a_anchor);
		out.m[3][0] = at.x;
		out.m[3][1] = at.y;
		out.m[3][2] = at.z;
		return out;
	}

	Pose ToPose(const RE::NiTransform& a_transform, const RE::NiPoint3& a_anchor)
	{
		const auto& e = a_transform.rotate.entry;
		Quat        q;
		const float trace = e[0][0] + e[1][1] + e[2][2];
		if (trace > 0) {
			const float s = 2 * std::sqrt(trace + 1);
			q = { (e[2][1] - e[1][2]) / s, (e[0][2] - e[2][0]) / s, (e[1][0] - e[0][1]) / s, s / 4 };
		} else if (e[0][0] > e[1][1] && e[0][0] > e[2][2]) {
			const float s = 2 * std::sqrt((std::max)(1 + e[0][0] - e[1][1] - e[2][2], 1e-8f));
			q = { s / 4, (e[0][1] + e[1][0]) / s, (e[0][2] + e[2][0]) / s, (e[2][1] - e[1][2]) / s };
		} else if (e[1][1] > e[2][2]) {
			const float s = 2 * std::sqrt((std::max)(1 + e[1][1] - e[0][0] - e[2][2], 1e-8f));
			q = { (e[0][1] + e[1][0]) / s, s / 4, (e[1][2] + e[2][1]) / s, (e[0][2] - e[2][0]) / s };
		} else {
			const float s = 2 * std::sqrt((std::max)(1 + e[2][2] - e[0][0] - e[1][1], 1e-8f));
			q = { (e[0][2] + e[2][0]) / s, (e[1][2] + e[2][1]) / s, s / 4, (e[1][0] - e[0][1]) / s };
		}
		return { Nlerp(q, q, 0), Relative(a_transform.translate, a_anchor), a_transform.scale };
	}

	VertexLayout LayoutOf(const RE::BSGraphics::VertexDesc& a_desc)
	{
		using Vertex = RE::BSGraphics::Vertex;
		const auto offset = [&](Vertex::Flags a_flag, Vertex::Attribute a_attribute) { return a_desc.HasFlag(a_flag) ? a_desc.GetAttributeOffset(a_attribute) : VertexLayout::kNone; };
		// How long a vertex is, in units of four bytes, comes first.
		const auto stride = static_cast<std::uint32_t>(std::bit_cast<std::uint64_t>(a_desc) & 0xF) * 4;
		return { stride, offset(Vertex::VF_UV, Vertex::VA_TEXCOORD0), offset(Vertex::VF_SKINNED, Vertex::VA_SKINNING), a_desc.HasFlag(Vertex::VF_VERTEX) };
	}

	std::vector<Vec2> ReadTexture(const RE::BSTriShape& a_mesh, std::size_t a_vertices)
	{
		constexpr float kFar = 1000;  // times the texture over: no hair is that, so it is something else that was read
		const auto*     skin = a_mesh.GetGeometryRuntimeData().skinInstance.get();
		const auto*     partitions = skin ? skin->skinPartition.get() : nullptr;
		if (!partitions || !partitions->numPartitions || !partitions->partitions.data()) {
			return {};
		}
		// All partitions share one block of vertices.
		const auto* data = partitions->partitions[0].buffData;
		const auto  count = partitions->vertexCount ? partitions->vertexCount : a_mesh.GetTrishapeRuntimeData().vertexCount;
		if (!data || !data->rawVertexData || !data->vertexBuffer || !count || count != a_vertices) {
			return {};
		}
		// How long a vertex is, and where the block ends, the graphics card's copy tells for certain, as for the rest of the hair
		// (HairDiscovery.cpp).
		REX::W32::D3D11_BUFFER_DESC block{};
		data->vertexBuffer->GetDesc(&block);
		const auto layout = LayoutOf(data->vertexDesc);
		const auto stride = block.byteWidth % count ? layout.stride : block.byteWidth / count;
		if (layout.uv == VertexLayout::kNone || layout.uv + 2 * sizeof(std::uint16_t) > stride || std::size_t{ stride } * count > block.byteWidth) {
			return {};
		}
		std::vector<Vec2> out(a_vertices);
		for (std::size_t v = 0; v < a_vertices; ++v) {
			std::uint16_t half[2];
			std::memcpy(half, data->rawVertexData + v * stride + layout.uv, sizeof(half));
			out[v] = { StaticHair::HalfToFloat(half[0]), StaticHair::HalfToFloat(half[1]) };
			if (!(std::abs(out[v].x) < kFar && std::abs(out[v].y) < kFar)) {
				return {};
			}
		}
		return out;
	}

	namespace
	{
		struct Found
		{
			RE::BSGeometry* geometry;
			bool            attached;  // moves with one object instead of being skinned
		};

		bool IsUnder(const RE::NiAVObject* a_object, const RE::NiAVObject& a_ancestor)
		{
			for (; a_object; a_object = a_object->parent) {
				if (a_object == &a_ancestor) {
					return true;
				}
			}
			return false;
		}

		void Collect(RE::NiAVObject& a_object, const RE::NiAVObject& a_head, const LeftOut& a_leftOut, bool a_inFace, std::vector<Found>& a_out)
		{
			if (a_object.GetFlags().any(RE::NiAVObject::Flag::kHidden) || std::ranges::contains(a_leftOut.objects, &a_object)) {
				return;
			}
			if (auto* node = a_object.AsNode()) {
				const bool face = a_inFace || netimmerse_cast<RE::BSFaceGenNiNode*>(node) != nullptr;
				for (auto& child : node->GetChildren()) {
					if (child) {
						Collect(*child, a_head, a_leftOut, face, a_out);
					}
				}
				return;
			}
			auto* geometry = a_object.AsGeometry();
			if (!geometry || !geometry->AsTriShape()) {
				return;
			}
			const auto& data = geometry->GetGeometryRuntimeData();
			const auto* property = data.shaderProperty.get();
			if (!property || !property->material || property->material->GetType() != RE::BSShaderMaterial::Type::kLighting ||
				property->flags.any(RE::BSShaderProperty::EShaderPropertyFlag::kDecal, RE::BSShaderProperty::EShaderPropertyFlag::kDynamicDecal)) {
				return;
			}
			const auto feature = property->material->GetFeature();
			if (feature == RE::BSShaderMaterial::Feature::kHairTint || feature == RE::BSShaderMaterial::Feature::kEye) {
				return;
			}
			// Of the parts of a head only the skin: not brows, eyes, teeth or scars.
			if (a_inFace && feature != RE::BSShaderMaterial::Feature::kFaceGen) {
				return;
			}
			// Boots too, however far: a limit would have them come and go with every step, and hair jump each time.
			const auto* skin = data.skinInstance.get();
			if (!skin) {
				// A quiver or a shield, but not what is pinned to the head: hair goes around that by being styled to.
				if (data.rendererData && data.rendererData->rawVertexData && data.rendererData->rawIndexData && !IsUnder(geometry, a_head)) {
					a_out.push_back({ geometry, true });
				}
				return;
			}
			if (!skin->skinData || !skin->skinPartition || !skin->bones || skin->skinPartition->numPartitions == 0) {
				return;
			}
			if (!a_inFace) {
				bool onlyHead = true;  // a circlet, earrings
				for (std::uint32_t i = 0; onlyHead && i < skin->skinData->GetBoneCount(); ++i) {
					onlyHead = !skin->bones[i] || IsUnder(skin->bones[i], a_head);
				}
				if (onlyHead) {
					return;
				}
			}
			a_out.push_back({ geometry, false });
		}

		const RE::BSDismemberSkinInstance::Data* Pieces(const RE::NiSkinInstance& a_skin, std::uint32_t& a_count)
		{
			auto* pieces = netimmerse_cast<RE::BSDismemberSkinInstance*>(const_cast<RE::NiSkinInstance*>(&a_skin));
			a_count = pieces ? static_cast<std::uint32_t>((std::max)(pieces->GetRuntimeData().numPartitions, 0)) : 0;
			return pieces ? pieces->GetRuntimeData().partitions : nullptr;
		}

		// What the game hides because something else covers it is left out.
		bool CopySkinned(RE::BSGeometry& a_geometry, ColliderMesh& a_mesh, std::vector<CharacterMesh::Bone>& a_bones)
		{
			auto&       skin = *a_geometry.GetGeometryRuntimeData().skinInstance;
			const auto& partitions = *skin.skinPartition;
			const auto& first = partitions.partitions[0];
			const auto* raw = first.buffData ? first.buffData->rawVertexData : nullptr;
			const auto  bones = skin.skinData->GetBoneCount();
			const auto  count = partitions.vertexCount ? partitions.vertexCount : a_geometry.AsTriShape()->GetTrishapeRuntimeData().vertexCount;
			const auto  layout = LayoutOf(first.vertexDesc);
			if (!raw || !count || bones == 0 || bones > 256 || layout.skin == VertexLayout::kNone) {
				return false;
			}

			// All partitions share one block of vertices, whose bone numbers are the whole mesh's.
			a_mesh.vertices.resize(count);
			for (std::uint32_t v = 0; v < count; ++v) {
				const auto*   at = raw + std::size_t{ v } * layout.stride;
				auto&         out = a_mesh.vertices[v];
				std::uint16_t weights[4];
				std::uint8_t  indices[4];
				std::memcpy(weights, at + layout.skin, sizeof(weights));
				std::memcpy(indices, at + layout.skin + 8, sizeof(indices));
				float value[4], sum = 0;
				for (int i = 0; i < 4; ++i) {
					value[i] = indices[i] < bones ? (std::max)(StaticHair::HalfToFloat(weights[i]), 0.0f) : 0.0f;
					indices[i] = value[i] > 0 ? indices[i] : std::uint8_t{ 0 };
					sum += value[i];
				}
				if (!(sum > 1e-4f)) {
					value[0] = sum = 1;
					value[1] = value[2] = value[3] = 0;
				}
				out.weights = { value[0] / sum, value[1] / sum, value[2] / sum, value[3] / sum };
				out.bones = std::bit_cast<std::uint32_t>(indices);
				if (layout.positions) {
					std::memcpy(&out.position, at, sizeof(Vec3));
				}
			}
			if (!layout.positions) {
				auto* dynamic = a_geometry.AsDynamicTriShape();
				if (!dynamic) {
					return false;
				}
				auto&               positions = dynamic->GetDynamicTrishapeRuntimeData();
				RE::BSSpinLockGuard guard(positions.lock);
				if (!positions.dynamicData || positions.dataSize < std::size_t{ count } * 16) {
					return false;
				}
				for (std::uint32_t v = 0; v < count; ++v) {
					std::memcpy(&a_mesh.vertices[v].position, static_cast<const std::uint8_t*>(positions.dynamicData) + std::size_t{ v } * 16, sizeof(Vec3));
				}
			}

			std::uint32_t pieceCount = 0;
			const auto*   pieces = Pieces(skin, pieceCount);
			for (std::uint32_t p = 0; p < partitions.numPartitions; ++p) {
				const auto& partition = partitions.partitions[p];
				const auto* triangles = partition.triList ? partition.triList : partition.buffData ? partition.buffData->rawIndexData : nullptr;
				if (!triangles || (pieces && p < pieceCount && !pieces[p].visible)) {
					continue;
				}
				for (std::uint32_t i = 0; i < partition.triangles; ++i) {
					const auto a = triangles[i * 3], b = triangles[i * 3 + 1], c = triangles[i * 3 + 2];
					if (a < count && b < count && c < count && a != b && b != c && a != c) {
						a_mesh.triangles.insert(a_mesh.triangles.end(), { a, b, c });
					}
				}
			}
			if (a_mesh.triangles.empty()) {
				return false;
			}
			a_mesh.boneCount = bones;
			for (std::uint32_t i = 0; i < bones; ++i) {
				a_bones.push_back({ RE::NiPointer<RE::NiAVObject>(skin.bones[i]), ToMatrix(skin.skinData->GetBoneDataSkinToBone(i), {}), false });
			}
			return true;
		}

		bool CopyAttached(RE::BSGeometry& a_geometry, ColliderMesh& a_mesh, std::vector<CharacterMesh::Bone>& a_bones)
		{
			constexpr std::uint32_t kMostTriangles = 20000;
			const auto&             drawn = *a_geometry.GetGeometryRuntimeData().rendererData;
			const auto&             shape = a_geometry.AsTriShape()->GetTrishapeRuntimeData();
			const auto              layout = LayoutOf(drawn.vertexDesc);
			if (!layout.positions || layout.stride < sizeof(Vec3) || shape.triangleCount > kMostTriangles) {
				return false;
			}
			a_mesh.vertices.resize(shape.vertexCount);
			for (std::uint32_t v = 0; v < shape.vertexCount; ++v) {
				std::memcpy(&a_mesh.vertices[v].position, drawn.rawVertexData + std::size_t{ v } * layout.stride, sizeof(Vec3));
				a_mesh.vertices[v].weights = { 1, 0, 0, 0 };
			}
			for (std::uint32_t i = 0; i < shape.triangleCount; ++i) {
				const auto a = drawn.rawIndexData[i * 3], b = drawn.rawIndexData[i * 3 + 1], c = drawn.rawIndexData[i * 3 + 2];
				if (a < shape.vertexCount && b < shape.vertexCount && c < shape.vertexCount && a != b && b != c && a != c) {
					a_mesh.triangles.insert(a_mesh.triangles.end(), { a, b, c });
				}
			}
			a_mesh.boneCount = 1;
			a_bones.push_back({ RE::NiPointer<RE::NiAVObject>(&a_geometry), {}, true });
			return !a_mesh.triangles.empty();
		}
	}

	LeftOut FindLeftOut(const RE::BSGeometry& a_hair, std::span<const RE::NiPointer<RE::BSTriShape>> a_meshes)
	{
		LeftOut out;
		for (const auto& mesh : a_meshes) {
			out.objects.push_back(mesh.get());
		}
		auto*       reference = a_hair.GetUserData();
		const auto* person = reference ? reference->As<RE::Actor>() : nullptr;
		const auto* worn = person ? person->GetBiped(false).get() : nullptr;
		if (worn) {
			for (const auto slot : { RE::BIPED_OBJECTS::kHair, RE::BIPED_OBJECTS::kLongHair }) {
				const auto& piece = worn->objects[slot];
				const auto* object = piece.partClone.get();
				if (piece.item && piece.item->Is(RE::FormType::Armor) && object && !IsUnder(&a_hair, *object)) {
					out.objects.push_back(object);
				}
			}
		}
		return out;
	}

	std::size_t CharacterStamp(RE::NiAVObject& a_root, const RE::NiAVObject& a_head, const LeftOut& a_leftOut)
	{
		std::vector<Found> found;
		Collect(a_root, a_head, a_leftOut, false, found);
		std::size_t out = 14695981039346656037ull ^ found.size();
		const auto  add = [&](std::size_t a_value) { out = (out ^ a_value) * 1099511628211ull; };
		for (const auto& [geometry, attached] : found) {
			add(reinterpret_cast<std::size_t>(geometry));
			if (!attached) {
				const auto& skin = *geometry->GetGeometryRuntimeData().skinInstance;
				add(reinterpret_cast<std::size_t>(skin.skinPartition.get()));
				std::uint32_t count = 0;
				const auto*   pieces = Pieces(skin, count);
				for (std::uint32_t i = 0; pieces && i < count; ++i) {
					add(pieces[i].visible ? 1 : 2);
				}
			}
		}
		return out ? out : 1;
	}

	CharacterMesh CopyCharacter(RE::NiAVObject& a_root, const RE::NiAVObject& a_head, const LeftOut& a_leftOut)
	{
		std::vector<Found> found;
		Collect(a_root, a_head, a_leftOut, false, found);
		CharacterMesh out;
		for (const auto& [geometry, attached] : found) {
			ColliderMesh mesh;
			const auto   bones = out.bones.size();
			if (attached ? CopyAttached(*geometry, mesh, out.bones) : CopySkinned(*geometry, mesh, out.bones)) {
				out.meshes.push_back(std::move(mesh));
			} else {
				out.bones.resize(bones);
				logs::info("[TressFX] Hair does not keep out of '{}': its triangles cannot be read", geometry->name.c_str());
			}
		}
		return out;
	}
}
