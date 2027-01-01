#include "MovingHair.h"

#include <algorithm>
#include <stdexcept>

namespace DynamicHairPhysics::Strands
{
	namespace
	{
		constexpr float kHeld = 0.9f;       // headgear that holds hair this firmly has it go with the head
		constexpr float kShortest = 0.02f;  // units between the points of a strand. A helmet's fit may press several into one place

		void KeepApart(std::span<Vec3> a_strand)
		{
			Vec3 way{ 0, 0, -1 };
			for (std::size_t i = 1; i < a_strand.size(); ++i) {
				const Vec3 next = a_strand[i] - a_strand[i - 1];
				if (const float length = Length(next); length >= kShortest) {
					way = next / length;
				} else {
					a_strand[i] = a_strand[i - 1] + way * kShortest;
				}
			}
		}
	}

	MovingHair::MovingHair(std::shared_ptr<const Gpu> a_gpu, std::shared_ptr<const TracedHair> a_traced, std::span<const Resting> a_meshes, const KindPhysics& a_physics, const Collision& a_collision, float a_margin) :
		traced_(std::move(a_traced))
	{
		std::vector<std::span<const Math::Vec3>> positions;
		std::vector<Vec3>                        rest;
		std::vector<float>                       held;
		if (a_meshes.size() != traced_->firstVertex.size()) {
			throw std::invalid_argument("these are not the meshes the strands were found in");
		}
		for (std::size_t m = 0; m < a_meshes.size(); ++m) {
			if (traced_->firstVertex[m] != rest.size() || (!a_meshes[m].held.empty() && a_meshes[m].held.size() != a_meshes[m].positions.size())) {
				throw std::invalid_argument("a mesh does not have the vertices it had");
			}
			positions.push_back(a_meshes[m].positions);
			for (const auto& at : a_meshes[m].positions) {
				rest.push_back({ at.x, at.y, at.z });
			}
			held.insert(held.end(), a_meshes[m].held.begin(), a_meshes[m].held.end());
			held.resize(rest.size());
		}

		const auto each = traced_->pointsPerStrand;
		auto       points = traced_->Points(positions);
		auto       loose = traced_->loose;
		for (std::size_t i = 0; i < points.size(); ++i) {
			float       hold = 0;
			const auto& spot = traced_->spots[i];
			for (std::size_t k = 0; k < spot.vertex.size(); ++k) {
				hold += spot.share[k] > 0 ? spot.share[k] * held[spot.vertex[k]] : 0.0f;
			}
			if (hold >= kHeld) {
				loose[i] = StrandSet::kFixed;
			}
		}
		for (std::size_t first = 0; first < points.size(); first += each) {
			KeepApart(std::span(points).subspan(first, each));
		}

		std::vector<StrandSet> sets;
		std::ptrdiff_t         at = 0;
		for (std::size_t kind = 0; kind < kStrandKinds; ++kind) {
			if (const std::ptrdiff_t count = std::ptrdiff_t{ traced_->strands[kind] } * each; count) {
				const auto first = traced_->varied.begin() + at / each;
				sets.push_back({ a_physics[kind], { points.begin() + at, points.begin() + at + count }, { loose.begin() + at, loose.begin() + at + count }, { first, first + count / each } });
				kinds_.push_back(static_cast<StrandKind>(kind));
				at += count;
			}
		}
		const auto model = StrandModel::Build(*a_gpu, each, a_collision, sets);
		strands_ = std::make_unique<StrandInstance>(a_gpu, model);

		std::vector<MeshSkinner::Vertex> vertices;
		vertices.reserve(traced_->places.size());
		static_assert(TracedHair::kEach == MeshSkinner::kEach);
		for (const auto& place : traced_->places) {
			MeshSkinner::Vertex vertex{ rest[place.vertex], {} };
			std::ranges::transform(place.on, vertex.on.begin(), [](const TracedHair::Hold& a_hold) { return MeshSkinner::Hold{ a_hold.strand, a_hold.at, a_hold.weight }; });
			vertices.push_back(vertex);
		}
		meshes_ = std::make_unique<MeshSkinner>(a_gpu, *model, points, vertices, traced_->moving, traced_->edges, a_margin);
	}

	void MovingHair::SetPhysics(const KindPhysics& a_physics)
	{
		std::vector<Physics> parts;
		for (const auto kind : kinds_) {
			parts.push_back(a_physics[static_cast<std::size_t>(kind)]);
		}
		strands_->SetModel(strands_->Model().With(parts));
	}
}
