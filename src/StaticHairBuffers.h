#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <vector>

struct ID3D11Buffer;
struct ID3D11Device;
struct ID3D11DeviceContext;

// The vertex data of static hair: a skinned BSTriShape (HG Hairdos and others) keeps its vertices in GPU vertex
// buffers, not in a CPU block like a BSDynamicTriShape. No game types here, so the offline tests cover all of it.
namespace DynamicHairPhysics::StaticHair
{
	// Where the positions sit in the interleaved vertex buffer. Skyrim stores skinned positions as three floats;
	// the four bytes after them are the bitangent's x.
	struct VertexLayout
	{
		std::uint32_t vertexCount{ 0 };
		std::uint32_t stride{ 0 };
		std::uint32_t posOffset{ 0 };

		[[nodiscard]] std::size_t ByteSize() const noexcept { return static_cast<std::size_t>(vertexCount) * stride; }
	};

	// One position per vertex, laid out like dynamicData. w is not part of a static position: read as 0, never written.
	using Position = std::array<float, 4>;

	void ReadPositions(const VertexLayout& a_layout, const std::uint8_t* a_bytes, Position* a_out) noexcept;
	void WritePositions(const VertexLayout& a_layout, const Position* a_positions, std::uint8_t* a_bytes) noexcept;

	struct VertexWeights
	{
		std::array<float, 4>        weight{};
		std::array<std::uint8_t, 4> bone{};  // index in the skin instance's bone list
	};

	// The skinning stored in the vertices themselves (four half-float weights, then four bone indices), for meshes
	// whose NiSkinData carries no weights. False when the bytes do not look like skinning.
	[[nodiscard]] bool ReadVertexWeights(
		const VertexLayout&         a_layout,
		const std::uint8_t*         a_bytes,
		std::uint32_t               a_skinOffset,
		std::uint32_t               a_boneCount,
		std::vector<VertexWeights>& a_out);

	[[nodiscard]] float HalfToFloat(std::uint16_t a_half) noexcept;

	// The vertex buffers in the slots (TriShape::vertexBuffer) of one skin partition, what their owners put in them,
	// and the positions the hair shows.
	//
	// A slot owns one COM reference to its buffer, and others swap buffers in it: Dynamic Helmet Hair puts a fitted
	// copy in and later puts the previous buffer back, without looking at its contents again. So this class looks at
	// the slots before every use, holds a reference to each buffer in them (a freed buffer's address cannot come back
	// as another one), reads back what others wrote, and takes its own pose off a buffer that leaves the slots.
	//
	// Not thread-safe. The context is the immediate one: main thread, under the renderer lock.
	class SlotBuffers
	{
	public:
		using Slot = ID3D11Buffer**;

		SlotBuffers();
		~SlotBuffers();
		SlotBuffers(const SlotBuffers&) = delete;
		SlotBuffers& operator=(const SlotBuffers&) = delete;

		// a_authored: the mesh as its author made it (the engine's CPU copy), a_layout.ByteSize() bytes. It and the
		// slots must stay valid until the next Attach or destruction. Positions() becomes the authored pose and
		// keeps its address when the vertex count is unchanged. Restore first: the previous slots are forgotten.
		void Attach(const VertexLayout& a_layout, const std::uint8_t* a_authored, std::vector<Slot> a_slots);

		// False when someone swapped a buffer since the last Sync, or its contents have not arrived yet.
		[[nodiscard]] bool IsCurrent() const noexcept;

		// Catches up with swapped buffers and reads their contents back. Without a_wait that takes a few frames:
		// false until it is done. After that Positions() is what the hair shows.
		bool Sync(ID3D11Device* a_device, ID3D11DeviceContext* a_context, bool a_wait);

		// Uploads Positions() to every buffer in the slots. False (nothing written) when a slot is empty or holds a
		// buffer that is not known yet or cannot be written in place.
		bool Write(ID3D11DeviceContext* a_context);

		// Puts back what the buffers held before Write; Positions() follows.
		void Restore(ID3D11DeviceContext* a_context);

		// Puts one new writable buffer, holding the authored mesh, in every slot.
		bool InstallOwnBuffer(ID3D11Device* a_device, ID3D11DeviceContext* a_context);

		[[nodiscard]] bool                CanWrite() const noexcept;
		[[nodiscard]] bool                HasPose() const noexcept;  // a buffer still holds what Write put there
		[[nodiscard]] Position*           Positions() noexcept { return positions_.data(); }
		[[nodiscard]] const VertexLayout& Layout() const noexcept { return layout_; }
		// How many times someone else changed the buffers in the slots.
		[[nodiscard]] std::uint32_t SwapCount() const noexcept { return swapCount_; }

	private:
		struct Held;

		[[nodiscard]] const std::uint8_t* ContentsOf(const Held& a_held) const noexcept;
		[[nodiscard]] Held                Hold(ID3D11Buffer* a_buffer) const;
		void                              LookAtSlots(ID3D11DeviceContext* a_context);
		void                              ReadBack(ID3D11Device* a_device, ID3D11DeviceContext* a_context, bool a_wait, Held& a_held) const;
		void                              TakePoseOff(ID3D11DeviceContext* a_context, Held& a_held) const;
		void                              RefreshPositions();

		VertexLayout               layout_{};
		const std::uint8_t*        authored_{ nullptr };
		std::vector<Slot>          slots_;
		std::vector<ID3D11Buffer*> seen_;  // per slot; kept alive by held_
		std::vector<Held>          held_;  // one per distinct buffer in the slots
		std::vector<Position>      positions_;
		std::vector<std::uint8_t>  upload_;                // contents of uploadOf_ with the positions replaced
		const ID3D11Buffer*        uploadOf_{ nullptr };  // kept between writes: only the positions change
		std::uint32_t              swapCount_{ 0 };
	};
}
