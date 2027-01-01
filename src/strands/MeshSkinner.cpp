#include "MeshSkinner.h"

#include <algorithm>
#include <cstring>
#include <stdexcept>

namespace DynamicHairPhysics::Strands
{
	namespace
	{
		constexpr Vec3 kScalpCenter{ 0, 1.8f, 2.4f };  // in StrandInstance.cpp, too

		struct SkinConstants  // MeshSkin.hlsl
		{
			Quat          headTurn;
			Vec3          origin;
			float         cellSize{ 0 };
			Vec3          cells;
			float         margin{ 0 };
			Vec3          scalpCenter;
			std::uint32_t vertexCount{ 0 };
			std::uint32_t pointsPerStrand{ 0 };
			std::uint32_t movingCount{ 0 };
			std::uint32_t unused[2]{};
		};
		static_assert(sizeof(SkinConstants) == 80);

		struct GpuVertex
		{
			Vec3  rest;
			float fromRoot;
		};
		struct GpuHold
		{
			Vec3          offset;
			float         weight;
			std::uint32_t before;
			float         share;
			std::uint32_t strand;
			float         at;
		};
		struct GpuEdge
		{
			std::uint32_t other{ 0xFFFFFFFF };
			float         most{ 0 };
		};
		constexpr std::size_t kBeside = 8;       // BESIDE in MeshSkin.hlsl
		constexpr float       kStretch = 1.25f;  // times its length an edge may get
		constexpr int         kRounds = 4;       // even: the last one is back where the first began
	}

	MeshSkinner::MeshSkinner(std::shared_ptr<const Gpu> a_gpu, const StrandModel& a_model, std::span<const Vec3> a_points, std::span<const Vertex> a_vertices, std::uint32_t a_moving, std::span<const std::array<std::uint32_t, 2>> a_edges, float a_margin) :
		gpu_(std::move(a_gpu)), vertexCount_(static_cast<std::uint32_t>(a_vertices.size())), moving_(a_moving), margin_(a_margin)
	{
		const std::uint32_t each = a_model.vertsPerStrand, strands = a_model.points / each;
		if (a_points.size() != a_model.points || a_moving == 0 || a_moving > a_vertices.size()) {
			throw std::invalid_argument("a mesh does not go with these strands");
		}
		std::vector<GpuVertex> vertices;
		std::vector<GpuHold>   holds;
		vertices.reserve(a_vertices.size());
		holds.reserve(a_vertices.size() * kEach);
		for (const auto& vertex : a_vertices) {
			GpuVertex out{ vertex.rest, 0 };
			for (std::size_t k = 0; k < vertex.on.size(); ++k) {
				const auto& on = vertex.on[k];
				GpuHold     hold{};
				if (on.weight > 0) {
					if (on.strand >= strands) {
						throw std::invalid_argument("a vertex hangs on a strand that is not there");
					}
					const float at = std::clamp(on.at, 0.0f, static_cast<float>(each - 1));
					const auto  before = (std::min)(static_cast<std::uint32_t>(at), each - 2);
					const auto  first = on.strand * each;
					const float share = at - static_cast<float>(before);
					hold = { vertex.rest - Lerp(a_points[first + before], a_points[first + before + 1], share), on.weight, first + before, share, on.strand, at };
					if (k == 0) {
						for (std::uint32_t i = 0; i < before; ++i) {
							out.fromRoot += Length(a_points[first + i + 1] - a_points[first + i]);
						}
						out.fromRoot += share * Length(a_points[first + before + 1] - a_points[first + before]);
					}
				}
				holds.push_back(hold);
			}
			vertices.push_back(out);
		}
		std::vector<GpuEdge>     beside(a_vertices.size() * kBeside);
		std::vector<std::size_t> many(a_vertices.size());
		for (const auto& [a, b] : a_edges) {
			// Very short ones may still turn over.
			const float most = kStretch * Length(a_vertices[a].rest - a_vertices[b].rest) + 0.05f;
			if (many[a] < kBeside) {
				beside[a * kBeside + many[a]++] = { b, most };
			}
			if (many[b] < kBeside) {
				beside[b * kBeside + many[b]++] = { a, most };
			}
		}
		beside_ = gpu_->Structured(sizeof(GpuEdge), static_cast<std::uint32_t>(beside.size()), beside.data(), false);
		vertices_ = gpu_->Structured(sizeof(GpuVertex), vertexCount_, vertices.data(), false);
		holds_ = gpu_->Structured(sizeof(GpuHold), vertexCount_ * static_cast<std::uint32_t>(kEach), holds.data(), false);
		points_ = gpu_->Structured(sizeof(Vec4), a_model.points, nullptr, true);
		frames_ = gpu_->Structured(sizeof(Vec4), a_model.points, nullptr, true);
		visible_ = gpu_->Structured(sizeof(float), strands, nullptr, true);
		const std::vector<float> gaps(vertexCount_, -1.0f);
		gaps_ = gpu_->Structured(sizeof(float), vertexCount_, gaps.data(), true);
		for (auto& moved : moved_) {
			moved = gpu_->Structured(sizeof(Vec4), vertexCount_, nullptr, true);
		}
		constants_ = gpu_->Constants(sizeof(SkinConstants));
		for (auto& back : back_) {
			back.buffer = gpu_->Readable(moving_ * sizeof(Vec4));
		}
	}

	void MeshSkinner::Skin(ID3D11DeviceContext* a_context, const StrandInstance& a_hair, const MeshCollider* a_collider, bool a_restarted, double a_time)
	{
		const auto& model = a_hair.Model();
		const auto  each = model.vertsPerStrand;
		for (std::size_t i = 0; i < model.parts.size(); ++i) {
			const auto& part = model.parts[i];
			const auto  copy = [&](const Buffer& a_to, const Buffer& a_from, std::uint32_t a_first, std::uint32_t a_bytes) {
				const D3D11_BOX box{ 0, 0, 0, a_bytes, 1, 1 };
				a_context->CopySubresourceRegion(a_to.buffer.Get(), 0, a_first, 0, 0, a_from.buffer.Get(), 0, &box);
			};
			copy(points_, a_hair.Positions(i), part.firstPoint * sizeof(Vec4), part.strands * each * sizeof(Vec4));
			copy(frames_, a_hair.Frames(i), part.firstPoint * sizeof(Vec4), part.strands * each * sizeof(Vec4));
			copy(visible_, a_hair.Visible(i), part.firstPoint / each * sizeof(float), part.strands * sizeof(float));
		}

		SkinConstants constants;
		constants.headTurn = a_hair.HeadTurn();
		if (a_collider) {
			const auto& volume = a_collider->GetVolume();
			constants.origin = volume.origin;
			constants.cellSize = volume.cellSize;
			constants.cells = { static_cast<float>(volume.cells[0]), static_cast<float>(volume.cells[1]), static_cast<float>(volume.cells[2]) };
		}
		constants.margin = margin_;
		constants.scalpCenter = kScalpCenter;
		constants.vertexCount = vertexCount_;
		constants.pointsPerStrand = each;
		constants.movingCount = moving_;
		Gpu::Upload(a_context, constants_, &constants, sizeof(constants));

		ID3D11SamplerState* const sampler = gpu_->LinearSampler();
		a_context->CSSetSamplers(0, 1, &sampler);
		SetConstants(a_context, constants_);
		const std::uint32_t groups = (vertexCount_ + 63) / 64;
		const auto          run = [&](Gpu::Shader a_shader, const Buffer* a_from, const Buffer& a_to) {
			// Never the same one as both: it is taken off the one side before it goes to the other.
			SetUavs(a_context, { nullptr, nullptr });
			SetSrvs(a_context, 7, { a_from ? a_from->srv.Get() : nullptr });
			SetUavs(a_context, { gaps_.uav.Get(), a_to.uav.Get() });
			gpu_->Run(a_context, a_shader, groups);
		};
		SetSrvs(a_context, 0, { vertices_.srv.Get(), holds_.srv.Get(), points_.srv.Get(), frames_.srv.Get(), visible_.srv.Get(), a_collider ? a_collider->Draped() : nullptr, beside_.srv.Get() });
		if (a_restarted) {
			run(Gpu::kMeshMeasure, nullptr, moved_[0]);
		}
		if (a_hair.Ready()) {
			run(Gpu::kMeshSkin, nullptr, moved_[0]);
			for (int round = 0; round < kRounds; ++round) {
				run(Gpu::kMeshTogether, &moved_[round % 2], moved_[1 - round % 2]);
			}
			run(Gpu::kMeshFinish, &moved_[0], moved_[1]);
			// When the card is that far behind, what is oldest will never be read.
			auto&           back = *std::ranges::min_element(back_, {}, &OnItsWay::number);
			const D3D11_BOX box{ 0, 0, 0, static_cast<UINT>(moving_ * sizeof(Vec4)), 1, 1 };
			a_context->CopySubresourceRegion(back.buffer.Get(), 0, 0, 0, 0, moved_[1].buffer.Get(), 0, &box);
			back.number = ++number_;
			back.time = a_time;
		}
		Unbind(a_context);
	}

	bool MeshSkinner::Read(ID3D11DeviceContext* a_context, std::vector<Vec4>& a_out, double& a_time)
	{
		OnItsWay* oldest = nullptr;
		for (auto& back : back_) {
			if (back.number && (!oldest || back.number < oldest->number)) {
				oldest = &back;
			}
		}
		if (!oldest) {
			return false;
		}
		D3D11_MAPPED_SUBRESOURCE mapped{};
		const HRESULT            result = a_context->Map(oldest->buffer.Get(), 0, D3D11_MAP_READ, D3D11_MAP_FLAG_DO_NOT_WAIT, &mapped);
		if (result == DXGI_ERROR_WAS_STILL_DRAWING) {
			return false;
		}
		if (FAILED(result)) {
			throw GpuError{ "vertices back from the graphics card", result };
		}
		a_out.resize(moving_);
		std::memcpy(a_out.data(), mapped.pData, a_out.size() * sizeof(Vec4));
		a_context->Unmap(oldest->buffer.Get(), 0);
		a_time = oldest->time;
		oldest->number = 0;
		return true;
	}
}
