#include "StrandModel.h"

#include "Neighbours.h"

#include <algorithm>
#include <stdexcept>

namespace DynamicHairPhysics::Strands
{
	namespace
	{
		constexpr std::uint32_t kThreadGroup = 64;

		// What the style itself carries, per vertex and unit of gravity, so that the hair hangs still in the shape the author
		// gave it. The rest of the weight pulls along the strand, as it does in real hair: holding that too would leave the
		// strand weightless, and one that lies on a shoulder would crumple.
		void StyleSupport(const Vec3* a_strand, std::uint32_t a_count, Vec4* a_out)
		{
			constexpr Vec3 down{ 0, 0, -1 };
			Vec3           pull;  // of what hangs below, on this vertex
			for (std::uint32_t i = a_count - 1; i > 0; --i) {
				const Vec3 along = Normalize(a_strand[i] - a_strand[i - 1]);
				const Vec3 load = down + pull;
				pull = along * (std::max)(Dot(load, along), 0.0f);
				const Vec3 support = pull - load;
				a_out[i] = { support.x, support.y, support.z, 0 };
			}
		}

		ModelPart BuildPart(const Gpu& a_gpu, std::uint32_t verts, const StrandSet& a_set)
		{
			ModelPart part;
			part.physics = a_set.physics;
			part.strands = static_cast<std::uint32_t>(a_set.positions.size() / verts);
			part.paddedStrands = (part.strands + kThreadGroup - 1) / kThreadGroup * kThreadGroup;

			std::vector<Vec4>  positions(static_cast<std::size_t>(part.paddedStrands) * verts);
			std::vector<float> lengths(positions.size());
			std::vector<Vec4>  support(positions.size());
			double             totalLength = 0;
			for (std::uint32_t strand = 0; strand < part.paddedStrands; ++strand) {
				const std::uint32_t source = (std::min)(strand, part.strands - 1);
				const Vec3*         in = a_set.positions.data() + static_cast<std::size_t>(source) * verts;
				const auto          first = static_cast<std::size_t>(strand) * verts;
				StyleSupport(in, verts, support.data() + first);
				for (std::uint32_t i = 0; i < verts; ++i) {
					// The first two are fixed to the head. What else is only held to it still has to be moved out of the way of things.
					const float loose = a_set.loose.empty() ? 1.0f : a_set.loose[static_cast<std::size_t>(source) * verts + i];
					positions[first + i] = { in[i].x, in[i].y, in[i].z, i < 2 || loose < 0 ? 0.0f : (std::max)(loose, 0.01f) };
					lengths[first + i] = i + 1 < verts ? Length(in[i + 1] - in[i]) : 0.0f;
					if (strand < part.strands) {
						totalLength += lengths[first + i];
					}
				}
			}
			part.segmentLength = (std::max)(static_cast<float>(totalLength / (static_cast<double>(part.strands) * (verts - 1))), 1e-3f);

			const auto count = static_cast<std::uint32_t>(positions.size());
			part.initialPositions = a_gpu.Structured(sizeof(Vec4), count, positions.data(), false);
			part.restLengths = a_gpu.Structured(sizeof(float), count, lengths.data(), false);
			part.support = a_gpu.Structured(sizeof(Vec4), count, support.data(), false);

			struct BoneSkinningData
			{
				Vec4 index;
				Vec4 weight;
			};
			const std::vector<BoneSkinningData> skinning(part.paddedStrands, { {}, { 1, 0, 0, 0 } });
			part.skinning = a_gpu.Structured(sizeof(BoneSkinningData), part.paddedStrands, skinning.data(), false);

			auto varied = a_set.varied;
			varied.resize(part.paddedStrands);
			part.varied = a_gpu.Structured(sizeof(Vec2), part.paddedStrands, varied.data(), false);

			auto neighbours = Neighbours::Find(a_set.positions, verts);
			neighbours.beside.resize(static_cast<std::size_t>(part.paddedStrands) * Neighbours::kEach);
			neighbours.layers.resize(part.paddedStrands, neighbours.layers.back());
			part.neighbours = a_gpu.Structured(sizeof(Neighbours::Beside), static_cast<std::uint32_t>(neighbours.beside.size()), neighbours.beside.data(), false);
			part.layers = a_gpu.Structured(sizeof(float), part.paddedStrands, neighbours.layers.data(), false);
			return part;
		}
	}

	ColliderBox StrandModel::Space(float a_coarser) const
	{
		const float side = (std::min)(reach, 32.0f) + 3;
		return { { -side, -side, -reach - 3 }, { side, side, (std::min)(reach, 18.0f) + 3 }, collision.cellSize * a_coarser };
	}

	std::shared_ptr<const StrandModel> StrandModel::Build(const Gpu& a_gpu, std::uint32_t a_vertsPerStrand, const Collision& a_collision, std::span<const StrandSet> a_sets)
	{
		if (a_vertsPerStrand < 8 || kThreadGroup % a_vertsPerStrand != 0) {
			throw std::invalid_argument("only strands of 8, 16, 32 or 64 points can be moved");
		}
		auto model = std::make_shared<StrandModel>();
		model->vertsPerStrand = a_vertsPerStrand;
		model->collision = a_collision;
		for (const auto& set : a_sets) {
			if (set.positions.empty() || set.positions.size() % a_vertsPerStrand != 0 || (!set.loose.empty() && set.loose.size() != set.positions.size()) || (!set.varied.empty() && set.varied.size() * a_vertsPerStrand != set.positions.size())) {
				throw std::invalid_argument("strands do not have as many points as they should");
			}
			for (std::size_t first = 0; first < set.positions.size(); first += a_vertsPerStrand) {
				float length = Length(set.positions[first]);
				for (std::uint32_t v = 1; v < a_vertsPerStrand; ++v) {
					length += Length(set.positions[first + v] - set.positions[first + v - 1]);
				}
				model->reach = (std::max)(model->reach, length);
			}
			auto part = BuildPart(a_gpu, a_vertsPerStrand, set);
			part.firstPoint = model->points;
			model->points += part.strands * a_vertsPerStrand;
			model->parts.push_back(std::move(part));
		}
		return model;
	}

	std::shared_ptr<const StrandModel> StrandModel::With(std::span<const Physics> a_physics) const
	{
		auto out = std::make_shared<StrandModel>(*this);
		for (std::size_t i = 0; i < out->parts.size() && i < a_physics.size(); ++i) {
			out->parts[i].physics = a_physics[i];
		}
		return out;
	}
}
