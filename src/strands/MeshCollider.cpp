#include "MeshCollider.h"

#include "Inside.h"
#include "SdfConstants.h"

#include <algorithm>
#include <stdexcept>
#include <utility>

namespace DynamicHairPhysics::Strands
{
	namespace
	{
		constexpr int   kMostCells = 160;  // along each side. All of them are cleared in one dispatch, which takes 65535 groups of 64
		constexpr float kMarkCell = 1.25f * kInsideApart;  // units. In cells as far apart as the points some would get two and some none

		struct MarkConstants  // InsideMarks.hlsl
		{
			Vec3          origin;
			float         cellSize;
			std::uint32_t first, count;
			float         weight;
			float         unused;
		};
	}

	namespace
	{
		struct PosedVertex  // SkinCollider.hlsl
		{
			Vec3          position;
			std::uint32_t bones;
			Vec3          weights;
			std::uint32_t firstBone;
		};
		static_assert(sizeof(PosedVertex) == 32);

		PosedVertex Pack(const ColliderVertex& a_vertex, std::uint32_t a_firstBone)
		{
			const auto& w = a_vertex.weights;
			const float sum = w.x + w.y + w.z + w.w;
			return { a_vertex.position, a_vertex.bones, sum > 1e-6f ? Vec3{ w.x, w.y, w.z } / sum : Vec3{ 1, 0, 0 }, a_firstBone };
		}
	}

	MeshCollider::MeshCollider(std::shared_ptr<const Gpu> a_gpu, std::span<const ColliderMesh> a_meshes) : gpu_(std::move(a_gpu))
	{
		std::vector<PosedVertex>   vertices;
		std::vector<std::uint32_t> indices;
		for (const auto& mesh : a_meshes) {
			if (mesh.vertices.empty() || mesh.triangles.size() < 3) {
				boneCount_ += mesh.boneCount;
				continue;
			}
			const auto first = static_cast<std::uint32_t>(vertices.size());
			for (const auto& vertex : mesh.vertices) {
				vertices.push_back(Pack(vertex, boneCount_));
			}
			for (std::size_t i = 0; i < mesh.triangles.size(); ++i) {
				const std::uint32_t rims = i / 3 < mesh.rims.size() ? mesh.rims[i / 3] >> (i % 3) : 0;
				indices.push_back(first + mesh.triangles[i] | (rims & 1) << 31 | (rims >> 3 & 1) << 30);
			}
			boneCount_ += mesh.boneCount;
		}
		firstMark_ = static_cast<std::uint32_t>(vertices.size());
		std::vector<float> depths;
		std::uint32_t      bone = 0;
		for (const auto& mesh : a_meshes) {
			for (const auto& [at, depth] : mesh.inside) {
				vertices.push_back(Pack(at, bone));
				depths.push_back(depth);
			}
			bone += mesh.boneCount;
		}
		markCount_ = static_cast<std::uint32_t>(depths.size());
		if (markCount_) {
			depths_ = gpu_->Structured(sizeof(float), markCount_, depths.data(), false);
		}
		if (indices.empty()) {
			throw std::invalid_argument("a collider needs at least one triangle");
		}
		triangleCount_ = static_cast<std::uint32_t>(indices.size() / 3);
		vertices_ = gpu_->Structured(sizeof(PosedVertex), static_cast<std::uint32_t>(vertices.size()), vertices.data(), false);
		indices_ = gpu_->Structured(sizeof(std::uint32_t), triangleCount_ * 3, indices.data(), false);
		skinned_ = gpu_->Structured(sizeof(Vec4) * 2, static_cast<std::uint32_t>(vertices.size()), nullptr, true);
		bones_ = gpu_->Dynamic(sizeof(Vec4), boneCount_ * 3);
		for (auto& constants : constants_) {
			constants = gpu_->Constants(sizeof(SdfConstants));
		}
		markConstants_ = gpu_->Constants(sizeof(MarkConstants));
		chestConstants_ = gpu_->Constants(sizeof(SdfConstants));
		skinConstants_ = gpu_->Constants(16);
		vertexCount_ = static_cast<std::uint32_t>(vertices.size());
		rows_.resize(static_cast<std::size_t>(boneCount_) * 3);
	}

	void MeshCollider::SetVolume(const ColliderBox& a_box)
	{
		if (nearest_.buffer && a_box == box_) {
			return;
		}
		constexpr int kSpare = 3;  // so that there is a cell past each end to blend with
		const Vec3    size = a_box.max - a_box.min;
		const float   cell = (std::max)(a_box.cellSize, (std::max)({ size.x, size.y, size.z }) / static_cast<float>(kMostCells - kSpare - 1));
		const auto    cells = [&](float a_length) { return std::clamp(static_cast<int>(std::ceil(a_length / cell)) + kSpare, 4, kMostCells); };
		const Volume  next{ a_box.min, cell, { cells(size.x), cells(size.y), cells(size.z) } };
		if (!nearest_.buffer || !std::ranges::equal(next.cells, volume_.cells)) {
			const auto x = static_cast<std::uint32_t>(next.cells[0]), y = static_cast<std::uint32_t>(next.cells[1]), z = static_cast<std::uint32_t>(next.cells[2]);
			nearest_ = gpu_->Structured(sizeof(std::uint32_t), x * y * z, nullptr, true);
			for (auto& field : field_) {
				field = gpu_->Cells(DXGI_FORMAT_R16_FLOAT, x, y, z);
			}
			draped_ = gpu_->Cells(DXGI_FORMAT_R16G16_FLOAT, x, y, z);
		}
		const auto marks = [&](int a_cells) { return static_cast<std::uint32_t>(static_cast<float>(a_cells) * cell / kMarkCell) + 2; };
		marks_ = markCount_ ? gpu_->Cells(DXGI_FORMAT_R32_UINT, marks(next.cells[0]), marks(next.cells[1]), marks(next.cells[2])) : Grid{};
		box_ = a_box;
		volume_ = next;
		newVolume_ = true;
	}

	void MeshCollider::EachCell(ID3D11DeviceContext* a_context, Gpu::Shader a_shader) const
	{
		const auto groups = [&](int a_axis) { return static_cast<std::uint32_t>((volume_.cells[a_axis] + 3) / 4); };
		gpu_->Run(a_context, a_shader, groups(0), groups(1), groups(2));
	}

	void MeshCollider::UploadConstants(ID3D11DeviceContext* a_context, const Posed& a_posed)
	{
		for (std::size_t i = 0; i < a_posed.bones.size() && i < boneCount_; ++i) {
			const auto& m = a_posed.bones[i].m;  // row vectors; the shader wants one row per output axis
			for (int axis = 0; axis < 3; ++axis) {
				rows_[i * 3 + axis] = { m[0][axis], m[1][axis], m[2][axis], m[3][axis] };
			}
		}
		Gpu::Upload(a_context, bones_, rows_.data(), rows_.size() * sizeof(Vec4));

		SdfConstants chest{};
		chest.SetVolume(volume_, {});
		chest.SetChest(a_posed.stance.chest.position, a_posed.stance.chest.rotation);
		chest.headTurn = a_posed.stance.head;
		Gpu::Upload(a_context, chestConstants_, &chest, sizeof(chest));

		if (!std::exchange(newVolume_, false)) {
			return;
		}
		const auto spreads = Spreads();
		for (std::size_t i = 0; i <= spreads.size(); ++i) {
			SdfConstants constants{};
			constants.SetVolume(volume_, {});
			constants.spreadBy = i ? spreads[i - 1] : 0;
			constants.whichSpread = i == 1 ? 1 : i == spreads.size() ? 2 : 0;
			constants.markCell = markCount_ ? kMarkCell : 0.0f;
			Gpu::Upload(a_context, constants_[i], &constants, sizeof(constants));
		}
		const std::uint32_t skin[4]{ vertexCount_ };
		Gpu::Upload(a_context, skinConstants_, skin, sizeof(skin));
		constexpr float     kEach = kInsideApart / kMarkCell;
		const MarkConstants constants{ volume_.origin, kMarkCell, firstMark_, markCount_, kEach * kEach * kEach, 0 };
		Gpu::Upload(a_context, markConstants_, &constants, sizeof(constants));
	}

	void MeshCollider::Update(ID3D11DeviceContext* a_context, std::span<const Posed> a_all)
	{
		// Colliders know nothing of each other: every pass for all of them, and only then the next, as in HairInstance::Simulate().
		const auto each = [&](auto&& a_do) {
			Unbind(a_context);
			for (const auto& posed : a_all) {
				a_do(*posed.collider);
			}
		};
		for (const auto& posed : a_all) {
			posed.collider->UploadConstants(a_context, posed);
		}
		each([&](MeshCollider& a) {
			SetSrvs(a_context, 0, { a.vertices_.srv.Get(), a.bones_.srv.Get() });
			SetUavs(a_context, { a.skinned_.uav.Get() });
			SetConstants(a_context, a.skinConstants_);
			a.gpu_->Run(a_context, Gpu::kSkinCollider, (a.vertexCount_ + 63) / 64);
		});
		each([&](MeshCollider& a) {
			if (a.markCount_) {
				constexpr UINT none[4]{};
				a_context->ClearUnorderedAccessViewUint(a.marks_.uav.Get(), none);
				SetConstants(a_context, a.markConstants_);
				SetSrvs(a_context, 0, { a.skinned_.srv.Get(), a.depths_.srv.Get() });
				SetUavs(a_context, { a.marks_.uav.Get() });
				a.gpu_->Run(a_context, Gpu::kMarkInside, (a.markCount_ + 63) / 64);
			}
		});
		const auto triangles = [&](MeshCollider& a) {
			SetConstants(a_context, a.constants_[0]);
			SetSrvs(a_context, 0, { a.indices_.srv.Get(), a.skinned_.srv.Get(), nullptr, nullptr, nullptr, a.marks_.srv.Get() });
			SetUavs(a_context, { nullptr, nullptr, a.nearest_.uav.Get(), nullptr, nullptr, nullptr, nullptr, a.field_[0].uav.Get() });
		};
		each([&](MeshCollider& a) {
			triangles(a);
			a.gpu_->Run(a_context, Gpu::kSdfClear, static_cast<std::uint32_t>((a.volume_.cells[0] * a.volume_.cells[1] * a.volume_.cells[2] + 63) / 64));
		});
		each([&](MeshCollider& a) {
			triangles(a);
			a.gpu_->Run(a_context, Gpu::kSdfBuild, (a.triangleCount_ + 63) / 64);
		});
		each([&](MeshCollider& a) {
			triangles(a);
			a.EachCell(a_context, Gpu::kSdfFinish);
		});
		for (std::size_t i = 0; i < kSpreads.size(); ++i) {
			each([&](MeshCollider& a) {
				if (i < a.Spreads().size()) {
					SetConstants(a_context, a.constants_[i + 1]);
					SetSrvs(a_context, 2, { a.field_[i % 2].srv.Get(), nullptr, nullptr, a.marks_.srv.Get() });
					SetUavs(a_context, { nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, a.field_[(i + 1) % 2].uav.Get() });
					a.EachCell(a_context, Gpu::kSdfSpread);
				}
			});
		}
		each([&](MeshCollider& a) {
			ID3D11SamplerState* const sampler = a.gpu_->LinearSampler();
			a_context->CSSetSamplers(0, 1, &sampler);
			SetConstants(a_context, a.chestConstants_);
			SetSrvs(a_context, 2, { a.Field() });
			SetUavs(a_context, { nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, nullptr, a.draped_.uav.Get() });
			a.EachCell(a_context, Gpu::kSdfDrape);
		});
		Unbind(a_context);
	}
}
