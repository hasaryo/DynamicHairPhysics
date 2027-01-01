#pragma once

#include "Gpu.h"
#include "VectorMath.h"

#include <memory>
#include <span>

// From StrandHair (see NOTICE.txt).
namespace DynamicHairPhysics::Strands
{
	struct ColliderVertex
	{
		Vec3          position;  // the mesh's skin space
		std::uint32_t bones{ 0 };  // four 8-bit indices into the mesh's own bones
		Vec4          weights;
	};
	static_assert(sizeof(ColliderVertex) == 32);

	struct ColliderMark
	{
		ColliderVertex at;
		float          depth;  // units to where the inside ends
	};

	struct ColliderMesh
	{
		std::vector<ColliderVertex> vertices;
		std::vector<std::uint32_t>  triangles;  // three per triangle, counter-clockwise from outside
		std::uint32_t               boneCount{ 0 };
		// Per triangle, or empty: where the surface ends, as it does at the rim of a collar once its inner side was left out. Bit k:
		// at the edge from corner k to the next. Bit 3 + k: in corner k.
		std::vector<std::uint8_t> rims;
		// Points in the space that hair cannot get into, kInsideApart from each other, which move with the same bones (Inside.h).
		// None in any mesh: then what is behind the nearest triangle is inside.
		std::vector<ColliderMark> inside;
	};

	// Space in the simulation, and how finely it is divided.
	struct ColliderBox
	{
		Vec3  min, max;
		float cellSize{ 1 };

		[[nodiscard]] ColliderBox And(const ColliderBox& b) const { return { Min(min, b.min), Max(max, b.max), (std::min)(cellSize, b.cellSize) }; }
		bool                      operator==(const ColliderBox&) const = default;
	};

	// How the one who wears the hair stands, in simulation space: it hangs from the head and over the back. See HairInstance::Stands().
	struct Stance
	{
		Pose chest;  // the upper back
		Quat head;
	};

	// What hair must not enter: the actor's skinned body and armor, as a signed distance field that is rebuilt on the GPU
	// every frame. The same bones always give the same field.
	class MeshCollider
	{
	public:
		// At least one of the meshes has to have a triangle. Only uses the device, as SetVolume() does. Both throw GpuError.
		MeshCollider(std::shared_ptr<const Gpu> a_gpu, std::span<const ColliderMesh> a_meshes);

		// What the field covers. A box too large for cells of that size gets larger ones.
		void SetVolume(const ColliderBox& a_box);

		struct Posed
		{
			MeshCollider*         collider;
			std::span<const Mat4> bones;  // skin space to simulation space for every bone of every mesh, in order
			Stance                stance;
		};
		// The compute stage is left dirty. Several take little longer than one, see HairInstance::Simulate().
		static void Update(ID3D11DeviceContext* a_context, std::span<const Posed> a_all);
		void        Update(ID3D11DeviceContext* a_context, std::span<const Mat4> a_bones, const Stance& a_stance)
		{
			const Posed posed{ this, a_bones, a_stance };
			Update(a_context, { &posed, 1 });
		}

		[[nodiscard]] std::uint32_t BoneCount() const { return boneCount_; }
		[[nodiscard]] std::uint32_t TriangleCount() const { return triangleCount_; }
		[[nodiscard]] ID3D11ShaderResourceView* Field() const { return field_[Spreads().size() % 2].srv.Get(); }
		// The same, and next to it with the space filled that hair spans when it hangs over a collar: from the back of the head to
		// each edge.
		[[nodiscard]] ID3D11ShaderResourceView* Draped() const { return draped_.srv.Get(); }

		struct Volume  // how the shaders see the field
		{
			Vec3  origin;
			float cellSize{ 1 };
			int   cells[3]{};
		};
		[[nodiscard]] const Volume& GetVolume() const { return volume_; }

	private:
		// How many cells farther each pass takes the distances: at most as far as they are known, so that none gets across a
		// surface. Together they reach the middle of the thickest body. Where the inside is marked they need not: the marks know how
		// deep it is there, and out in the open no one asks.
		static constexpr std::array kSpreads{ 1, 1, 2, 2, 4, 4, 8 };
		static constexpr std::array kMarkedSpreads{ 1, 1, 2, 4 };
		[[nodiscard]] std::span<const int> Spreads() const { return markCount_ ? std::span<const int>{ kMarkedSpreads } : kSpreads; }

		void EachCell(ID3D11DeviceContext* a_context, Gpu::Shader a_shader) const;
		void UploadConstants(ID3D11DeviceContext* a_context, const Posed& a_posed);

		std::shared_ptr<const Gpu> gpu_;
		Buffer                     skinConstants_;
		std::uint32_t              boneCount_{ 0 };
		std::uint32_t              triangleCount_{ 0 };
		std::uint32_t              vertexCount_{ 0 };
		std::uint32_t              firstMark_{ 0 }, markCount_{ 0 };  // ColliderMesh::inside, among the vertices
		Buffer                     vertices_;
		Buffer                     indices_;
		Buffer                     bones_;
		Buffer                     skinned_;
		Buffer                     nearest_;  // what triangles write to, all at once
		Grid                       field_[2];  // each pass reads one and writes the other
		Buffer                     depths_;
		Grid                       marks_;
		Buffer                     markConstants_;
		Buffer                     constants_[1 + kSpreads.size()];
		Grid                       draped_;
		Buffer                     chestConstants_;
		ColliderBox                box_;
		Volume                     volume_;
		bool                       newVolume_{ true };
		std::vector<Vec4>          rows_;
	};
}
